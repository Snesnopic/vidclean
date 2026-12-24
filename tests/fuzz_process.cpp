#include "vidclean.hpp"

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#ifdef _WIN32
#include <process.h>
#else
#include <unistd.h>
#endif

namespace {

std::filesystem::path fuzz_dir() {
#ifdef _WIN32
    const auto pid = static_cast<long long>(_getpid());
#else
    const auto pid = static_cast<long long>(getpid());
#endif
    const std::filesystem::path dir =
        std::filesystem::temp_directory_path() / ("vidclean_fuzz_" + std::to_string(pid));
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    return dir;
}

} // namespace

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, std::size_t size) {
    if (size < 4 || size > (1u << 20u)) return 0;

    vidclean::Config cfg;
    cfg.max_threads = 1;
    cfg.on_message = [](vidclean::MessageLevel, std::string_view) {};

    // 1. fuzz codec sample cleaners (h264/hevc/av1) + verifier + idempotence
    const uint8_t mode = data[0] % 3u;
    const uint8_t nlen = static_cast<uint8_t>((data[1] % 4u) + 1u);
    const vidclean::VideoCodec codec = (mode == 0u) ? vidclean::VideoCodec::h264
                                     : (mode == 1u) ? vidclean::VideoCodec::hevc
                                                    : vidclean::VideoCodec::av1;
    const std::vector<std::vector<uint8_t>> dummy_cfg = {
        {0x67, 0x64, 0x00, 0x1E, 0xAC},
        {0x68, 0xEB, 0xE3, 0xCB},
        {0x40, 0x01, 0x0C, 0x01},
        {0x42, 0x01, 0x01, 0x01},
        {0x44, 0x01, 0xC1, 0x72}
    };
    const auto sr = vidclean::clean_sample(data + 2, size - 2, codec, nlen, dummy_cfg, true, cfg);
    if (sr.parsed) {
        if (!vidclean::verify_sample_equal(data + 2, size - 2, sr.data.data(), sr.data.size(),
                                           codec, nlen, dummy_cfg, true, true, true)) {
            std::abort();
        }
        const auto sr2 = vidclean::clean_sample(sr.data.data(), sr.data.size(), codec, nlen, dummy_cfg, true, cfg);
        if (sr2.parsed) {
            if (!vidclean::verify_sample_equal(data + 2, size - 2, sr2.data.data(), sr2.data.size(),
                                               codec, nlen, dummy_cfg, true, true, true)) {
                std::abort();
            }
        }
    }

    // 2. fuzz full container parsers (isobmff, fmp4, annex-b, mpeg-ts) via per-pid temp files
    static const std::filesystem::path kDir = fuzz_dir();
    const std::filesystem::path in_p = kDir / "in.bin";
    const std::filesystem::path out_p = kDir / "out.bin";
    const std::filesystem::path out2_p = kDir / "out2.bin";
    {
        std::ofstream o(in_p, std::ios::binary | std::ios::trunc);
        o.write(reinterpret_cast<const char*>(data), static_cast<std::streamsize>(size));
    }
    if (vidclean::clean_file(in_p, out_p, cfg)) {
        if (!vidclean::verify_equal(in_p, out_p, cfg.on_message)) {
            std::abort();
        }
        // check idempotence on cleaned output
        vidclean::Stats st2;
        if (vidclean::clean_file(out_p, out2_p, cfg, &st2)) {
            if (!vidclean::verify_equal(out_p, out2_p, cfg.on_message)) {
                std::abort();
            }
        }
    }
    std::error_code ec;
    std::filesystem::remove(out_p, ec);
    std::filesystem::remove(out2_p, ec);
    return 0;
}
