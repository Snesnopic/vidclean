#include "messages.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <mutex>
#include <random>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <fcntl.h>
#include <io.h>
#include <process.h>
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#if defined(__APPLE__)
#include <copyfile.h>
#elif defined(__linux__)
#include <sys/xattr.h>
#endif
#endif

namespace vidclean::detail {

Messages::Messages(MessageSink sink, bool verbose)
    : sink_(std::move(sink)), verbose_(verbose), owner_(std::this_thread::get_id()) {}

void Messages::report(MessageLevel level, std::string text) {
    if (!sink_) {
        if (level == MessageLevel::info && !verbose_) return;
        const std::scoped_lock lock(mutex_);
        std::FILE* out = (level == MessageLevel::info) ? stdout : stderr;
        const char* prefix = (level == MessageLevel::error) ? "Error: "
                           : (level == MessageLevel::warning) ? "Warning: " : "";
        std::fprintf(out, "%s%s\n", prefix, text.c_str());
        return;
    }
    if (std::this_thread::get_id() == owner_) {
        sink_(level, text);
        return;
    }
    const std::scoped_lock lock(mutex_);
    pending_.emplace_back(level, std::move(text));
}

void Messages::flush() {
    if (!sink_) return;
    std::vector<std::pair<MessageLevel, std::string>> queued;
    {
        const std::scoped_lock lock(mutex_);
        queued.swap(pending_);
    }
    for (const auto& [level, text] : queued) {
        sink_(level, text);
    }
}

void run_parallel(std::size_t count, const Config& cfg,
                  const std::function<void(std::size_t)>& body) {
    if (count == 0) return;
    if (cfg.parallel_for) {
        cfg.parallel_for(count, body);
        return;
    }
    unsigned threads = cfg.max_threads;
    if (threads == 0) threads = std::thread::hardware_concurrency();
    if (threads <= 1 || count <= 1) {
        for (std::size_t i = 0; i < count; ++i) body(i);
        return;
    }
    threads = static_cast<unsigned>(std::min<std::size_t>(threads, count));

    std::atomic<std::size_t> next{0};
    std::mutex exc_mu;
    std::exception_ptr first_exc;
    std::vector<std::thread> workers;
    workers.reserve(threads - 1);

    auto worker = [&]() {
        try {
            while (true) {
                const std::size_t i = next.fetch_add(1, std::memory_order_relaxed);
                if (i >= count) break;
                body(i);
            }
        } catch (...) {
            const std::scoped_lock lock(exc_mu);
            if (!first_exc) first_exc = std::current_exception();
        }
    };

    for (unsigned t = 1; t < threads; ++t) workers.emplace_back(worker);
    worker();
    for (auto& w : workers) w.join();
    if (first_exc) std::rethrow_exception(first_exc);
}

namespace {

std::filesystem::path resolve_replace_target(const std::filesystem::path& target) {
    std::error_code ec;
    if (std::filesystem::is_symlink(target, ec) && !ec) {
        std::filesystem::path resolved = std::filesystem::canonical(target, ec);
        if (!ec && !resolved.empty()) return resolved;
    }
    return target;
}

uint64_t random_u64() {
    try {
        std::random_device rd;
        const uint64_t hi = static_cast<uint64_t>(rd());
        const uint64_t lo = static_cast<uint64_t>(rd());
        return (hi << 32u) ^ lo;
    } catch (...) {
        const auto now = std::chrono::steady_clock::now().time_since_epoch().count();
        return static_cast<uint64_t>(now) * 6364136223846793005ULL + 1442695040888963407ULL;
    }
}

unsigned long current_pid() {
#ifdef _WIN32
    return static_cast<unsigned long>(_getpid());
#else
    return static_cast<unsigned long>(::getpid());
#endif
}

void copy_file_metadata(const std::filesystem::path& src, const std::filesystem::path& dst) {
    std::error_code ec;
    const auto st = std::filesystem::status(src, ec);
    if (ec || !std::filesystem::is_regular_file(st)) return;

    std::filesystem::permissions(dst, st.permissions(), std::filesystem::perm_options::replace, ec);

#if defined(__APPLE__)
    (void)copyfile(src.c_str(), dst.c_str(), nullptr, COPYFILE_XATTR);
#elif defined(__linux__)
    const ssize_t list_len = listxattr(src.c_str(), nullptr, 0);
    if (list_len > 0) {
        std::vector<char> names(static_cast<std::size_t>(list_len));
        const ssize_t got = listxattr(src.c_str(), names.data(), names.size());
        if (got > 0) {
            std::size_t off = 0;
            const std::size_t end = static_cast<std::size_t>(got);
            std::vector<char> val;
            while (off < end) {
                const char* key = names.data() + off;
                const std::size_t klen = std::char_traits<char>::length(key);
                off += klen + 1u;
                if (klen == 0) continue;
                const ssize_t vlen = getxattr(src.c_str(), key, nullptr, 0);
                if (vlen < 0) continue;
                val.resize(static_cast<std::size_t>(vlen));
                if (vlen == 0 || getxattr(src.c_str(), key, val.data(), val.size()) == vlen) {
                    (void)setxattr(dst.c_str(), key, val.data(), val.size(), 0);
                }
            }
        }
    }
#endif
}

bool atomic_replace_file(const std::filesystem::path& tmp,
                         const std::filesystem::path& target,
                         std::string& err) {
    copy_file_metadata(target, tmp);
#ifdef _WIN32
    if (!MoveFileExW(tmp.c_str(), target.c_str(),
                     MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH)) {
        std::error_code ec;
        std::filesystem::remove(tmp, ec);
        err = "atomic replace failed";
        return false;
    }
    return true;
#else
    std::error_code ec;
    std::filesystem::rename(tmp, target, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        err = "atomic rename failed";
        return false;
    }
    return true;
#endif
}

} // namespace

bool check_replace_target_safe(const std::filesystem::path& output, std::string& err) {
    const std::filesystem::path target = resolve_replace_target(output);
#ifdef _WIN32
    const DWORD attrs = GetFileAttributesW(target.c_str());
    if (attrs == INVALID_FILE_ATTRIBUTES) {
        return true;
    }
    if ((attrs & FILE_ATTRIBUTE_DIRECTORY) != 0u) {
        err = "refusing to replace directory";
        return false;
    }
    if ((attrs & FILE_ATTRIBUTE_READONLY) != 0u) {
        err = "refusing to replace read-only file";
        return false;
    }
    HANDLE h = CreateFileW(target.c_str(), 0,
                           FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                           nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (h != INVALID_HANDLE_VALUE) {
        BY_HANDLE_FILE_INFORMATION info{};
        const bool ok_info = GetFileInformationByHandle(h, &info) != 0;
        CloseHandle(h);
        if (ok_info && info.nNumberOfLinks > 1u) {
            err = "refusing to replace hard-linked file";
            return false;
        }
    }
    return true;
#else
    struct stat st{};
    if (::stat(target.c_str(), &st) != 0) {
        return true;
    }
    if (!S_ISREG(st.st_mode)) {
        err = "refusing to replace non-regular file";
        return false;
    }
    if (st.st_nlink > 1) {
        err = "refusing to replace hard-linked file";
        return false;
    }
    if ((static_cast<unsigned>(st.st_mode) & 0222u) == 0u || ::access(target.c_str(), W_OK) != 0) {
        err = "refusing to replace read-only file";
        return false;
    }
    return true;
#endif
}

bool atomic_copy_file(const std::filesystem::path& input,
                      const std::filesystem::path& output,
                      std::string& err) {
    std::ifstream in(input, std::ios::binary);
    if (!in) {
        err = "cannot open input file";
        return false;
    }
    TempFile tf;
    if (!tf.create(output, err)) return false;

    std::vector<char> buf(1024u * 1024u);
    while (in) {
        in.read(buf.data(), static_cast<std::streamsize>(buf.size()));
        const std::streamsize got = in.gcount();
        if (got > 0 && !tf.write(buf.data(), static_cast<std::size_t>(got))) {
            err = "write failed";
            return false;
        }
    }
    if (!in.eof()) {
        err = "read failed";
        return false;
    }
    in.close();
    return tf.commit(err);
}

TempFile::~TempFile() {
    cleanup();
}

void TempFile::cleanup() {
    if (fp_) {
        std::fclose(fp_);
        fp_ = nullptr;
    }
    closed_ = false;
    if (!tmp_.empty()) {
        std::error_code ec;
        std::filesystem::remove(tmp_, ec);
        tmp_.clear();
    }
}

bool TempFile::create(const std::filesystem::path& target, std::string& err) {
    cleanup();
    if (!check_replace_target_safe(target, err)) return false;
    target_ = resolve_replace_target(target);
    const std::filesystem::path parent = target_.parent_path();
    const unsigned long pid = current_pid();
    static std::atomic<uint64_t> counter{0};
#ifndef _WIN32
    // keep existing overwrites private (0600) until metadata is copied; let umask govern new files
    std::error_code ex_ec;
    const mode_t create_mode = std::filesystem::exists(target_, ex_ec) ? 0600 : 0666;
#endif

    for (int attempt = 0; attempt < 64; ++attempt) {
        const uint64_t seq = counter.fetch_add(1, std::memory_order_relaxed);
        const uint64_t rnd = random_u64();
        char name[80];
        std::snprintf(name, sizeof(name), ".vidc-%lu-%016llx-%llu.tmp",
                      pid,
                      static_cast<unsigned long long>(rnd),
                      static_cast<unsigned long long>(seq));
        std::filesystem::path cand = parent / name;

#ifdef _WIN32
        HANDLE h = CreateFileW(cand.c_str(), GENERIC_WRITE, 0, nullptr,
                               CREATE_NEW, FILE_ATTRIBUTE_NORMAL, nullptr);
        if (h == INVALID_HANDLE_VALUE) {
            if (GetLastError() == ERROR_FILE_EXISTS) continue;
            err = "cannot create temporary file";
            return false;
        }
        const int fd = _open_osfhandle(reinterpret_cast<intptr_t>(h), _O_WRONLY | _O_BINARY);
        if (fd < 0) {
            CloseHandle(h);
            std::error_code ec;
            std::filesystem::remove(cand, ec);
            err = "cannot open temporary file handle";
            return false;
        }
        std::FILE* f = _fdopen(fd, "wb");
        if (!f) {
            _close(fd);
            std::error_code ec;
            std::filesystem::remove(cand, ec);
            err = "cannot wrap temporary file stream";
            return false;
        }
#else
        const int fd = ::open(cand.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, create_mode);
        if (fd < 0) {
            if (errno == EEXIST) continue;
            err = "cannot create temporary file";
            return false;
        }
        std::FILE* f = ::fdopen(fd, "wb");
        if (!f) {
            ::close(fd);
            std::error_code ec;
            std::filesystem::remove(cand, ec);
            err = "cannot wrap temporary file stream";
            return false;
        }
#endif
        tmp_ = std::move(cand);
        fp_ = f;
        closed_ = false;
        return true;
    }

    err = "cannot allocate unique temporary file";
    return false;
}

bool TempFile::write(const void* data, std::size_t len) {
    if (len == 0) return true;
    return fp_ != nullptr && std::fwrite(data, 1, len, fp_) == len;
}

bool TempFile::flush_and_close(std::string& err) {
    if (!fp_ || tmp_.empty()) {
        err = "temporary file not open";
        return false;
    }
    const bool flush_ok = std::fflush(fp_) == 0;
    const bool close_ok = std::fclose(fp_) == 0;
    fp_ = nullptr;
    if (!flush_ok || !close_ok) {
        cleanup();
        err = "write failed";
        return false;
    }
    closed_ = true;
    return true;
}

bool TempFile::commit_closed(std::string& err) {
    if (!closed_ || tmp_.empty()) {
        err = "temporary file not ready to commit";
        return false;
    }
    std::filesystem::path tmp = std::move(tmp_);
    tmp_.clear();
    closed_ = false;
    return atomic_replace_file(tmp, target_, err);
}

bool TempFile::commit(std::string& err) {
    if (!closed_) {
        if (!flush_and_close(err)) return false;
    }
    return commit_closed(err);
}

} // namespace vidclean::detail
