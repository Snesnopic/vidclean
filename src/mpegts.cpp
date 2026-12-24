#include "mpegts.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace vidclean::detail {

namespace {

constexpr std::size_t kTsPacketSize = 188u;
constexpr uint16_t kNullPid = 0x1FFFu;
constexpr std::size_t kTsBatchPackets = 5577u; // ~1 MiB (multiple of 188)

inline bool is_strippable_null_packet(const uint8_t* pkt) {
    // require sync 0x47, transport_error_indicator == 0, and PID == 0x1FFF
    if (pkt[0] != 0x47u) return false;
    if ((pkt[1] & 0x80u) != 0u) return false;
    const uint16_t pid = static_cast<uint16_t>(((static_cast<uint32_t>(pkt[1]) & 0x1Fu) << 8u) |
                                               static_cast<uint32_t>(pkt[2]));
    return pid == kNullPid;
}

} // namespace

bool is_mpegts_file(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in) return false;
    const std::streampos ep = in.tellg();
    if (ep < static_cast<std::streampos>(kTsPacketSize * 3u)) return false;
    const uint64_t fsz = static_cast<uint64_t>(ep);
    if ((fsz % kTsPacketSize) != 0u) return false;

    in.seekg(0);
    const std::size_t probe_pkts = static_cast<std::size_t>(std::min<uint64_t>(fsz / kTsPacketSize, 16u));
    std::vector<uint8_t> buf(probe_pkts * kTsPacketSize);
    in.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(buf.size()));
    if (in.gcount() != static_cast<std::streamsize>(buf.size())) return false;

    bool any_valid_afc = false;
    for (std::size_t i = 0; i < probe_pkts; ++i) {
        const uint8_t* p = buf.data() + i * kTsPacketSize;
        if (p[0] != 0x47u) return false;
        if ((p[3] & 0x30u) != 0u) any_valid_afc = true;
    }
    return any_valid_afc;
}

MpegTsProbe probe_unsupported_mpegts(const std::filesystem::path& path) {
    constexpr std::size_t kM2tsPacketSize = 192u;
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in) return MpegTsProbe::none;
    const std::streampos ep = in.tellg();
    if (ep < static_cast<std::streampos>(kTsPacketSize * 3u)) return MpegTsProbe::none;
    const uint64_t fsz = static_cast<uint64_t>(ep);
    in.seekg(0);

    const std::size_t to_read = static_cast<std::size_t>(std::min<uint64_t>(fsz, kM2tsPacketSize * 16u));
    std::vector<uint8_t> buf(to_read);
    in.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(buf.size()));
    const std::size_t got = static_cast<std::size_t>(in.gcount());

    if (got >= kM2tsPacketSize * 3u) {
        const std::size_t pkts = got / kM2tsPacketSize;
        bool sync_ok = true;
        bool any_afc = false;
        for (std::size_t i = 0; i < pkts; ++i) {
            const uint8_t* p = buf.data() + i * kM2tsPacketSize + 4u;
            if (p[0] != 0x47u) { sync_ok = false; break; }
            if ((p[3] & 0x30u) != 0u) any_afc = true;
        }
        if (sync_ok && any_afc) return MpegTsProbe::m2ts_192;
    }

    if ((fsz % kTsPacketSize) != 0u && got >= kTsPacketSize * 3u) {
        const std::size_t pkts = got / kTsPacketSize;
        bool sync_ok = true;
        bool any_afc = false;
        for (std::size_t i = 0; i < pkts; ++i) {
            const uint8_t* p = buf.data() + i * kTsPacketSize;
            if (p[0] != 0x47u) { sync_ok = false; break; }
            if ((p[3] & 0x30u) != 0u) any_afc = true;
        }
        if (sync_ok && any_afc) return MpegTsProbe::truncated_188;
    }

    return MpegTsProbe::none;
}

bool clean_mpegts_file(const std::filesystem::path& input,
                       const std::filesystem::path& output,
                       const Config& cfg,
                       Messages& msg,
                       Stats* out_stats) {
    std::ifstream in(input, std::ios::binary | std::ios::ate);
    if (!in) {
        msg.report(MessageLevel::error, "cannot open " + input.u8string());
        return false;
    }
    const std::streampos ep = in.tellg();
    if (ep <= 0) {
        msg.report(MessageLevel::warning, "empty file: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }
    const uint64_t file_size = static_cast<uint64_t>(ep);
    if ((file_size % kTsPacketSize) != 0u || file_size < kTsPacketSize * 3u) {
        msg.report(MessageLevel::warning, "not a standard 188-byte MPEG-TS file: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }
    in.seekg(0);

    // pass 1: verify 0x47 sync across every single packet and count null packets
    std::vector<uint8_t> buf(kTsBatchPackets * kTsPacketSize);
    uint64_t total_pkts = 0;
    uint64_t null_pkts = 0;
    uint64_t remaining = file_size;
    while (remaining > 0u) {
        const std::size_t chunk = static_cast<std::size_t>(std::min<uint64_t>(remaining, buf.size()));
        in.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(chunk));
        if (!in || in.gcount() != static_cast<std::streamsize>(chunk)) {
            msg.report(MessageLevel::error, "cannot read MPEG-TS file: " + input.u8string());
            return false;
        }
        const std::size_t pkts = chunk / kTsPacketSize;
        for (std::size_t i = 0; i < pkts; ++i) {
            const uint8_t* p = buf.data() + i * kTsPacketSize;
            if (p[0] != 0x47u) {
                msg.report(MessageLevel::warning, "MPEG-TS sync lost, leaving untouched: " + input.u8string());
                if (out_stats) out_stats->status = Status::skipped;
                return false;
            }
            ++total_pkts;
            if (is_strippable_null_packet(p)) ++null_pkts;
        }
        remaining -= chunk;
    }

    if (total_pkts - null_pkts < 3u) {
        msg.report(MessageLevel::warning, "MPEG-TS has fewer than 3 non-NULL packets, skipping: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }

    Stats st;
    st.status = Status::error;
    st.format = ContainerFormat::mpegts;
    st.input_bytes = file_size;
    st.ts_packets_total = total_pkts;

    if (!cfg.strip_ts_null_packets || null_pkts == 0u) {
        st.status = Status::unchanged;
        st.output_bytes = file_size;
        std::error_code eq_ec;
        const bool same = (input == output) || std::filesystem::equivalent(input, output, eq_ec);
        if (!same) {
            in.close();
            std::string err;
            if (!atomic_copy_file(input, output, err)) {
                msg.report(MessageLevel::error, "cannot copy unchanged file (" + err + "): " + output.u8string());
                st.status = Status::error;
                if (out_stats) *out_stats = st;
                return false;
            }
        }
        if (out_stats) *out_stats = st;
        return true;
    }

    // pass 2: stream non-null 188-byte packets into exclusive TempFile
    TempFile tf;
    std::string err;
    if (!tf.create(output, err)) {
        msg.report(MessageLevel::error, err + ": " + output.u8string());
        if (out_stats) *out_stats = st;
        return false;
    }

    in.clear();
    in.seekg(0);
    std::vector<uint8_t> out_buf;
    out_buf.reserve(buf.size());
    remaining = file_size;
    uint64_t written_pkts = 0;

    while (remaining > 0u) {
        const std::size_t chunk = static_cast<std::size_t>(std::min<uint64_t>(remaining, buf.size()));
        in.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(chunk));
        if (!in || in.gcount() != static_cast<std::streamsize>(chunk)) {
            msg.report(MessageLevel::error, "cannot read MPEG-TS file: " + input.u8string());
            if (out_stats) *out_stats = st;
            return false;
        }
        out_buf.clear();
        const std::size_t pkts = chunk / kTsPacketSize;
        for (std::size_t i = 0; i < pkts; ++i) {
            const uint8_t* p = buf.data() + i * kTsPacketSize;
            if (is_strippable_null_packet(p)) continue;
            out_buf.insert(out_buf.end(), p, p + kTsPacketSize);
            ++written_pkts;
        }
        if (!out_buf.empty() && !tf.write(out_buf.data(), out_buf.size())) {
            msg.report(MessageLevel::error, "failed writing MPEG-TS output: " + output.u8string());
            if (out_stats) *out_stats = st;
            return false;
        }
        remaining -= chunk;
    }

    if (!tf.flush_and_close(err)) {
        msg.report(MessageLevel::error, err + ": " + output.u8string());
        if (out_stats) *out_stats = st;
        return false;
    }

    if (cfg.verify && !verify_mpegts_equal(input, tf.path(), msg)) {
        msg.report(MessageLevel::error, "internal MPEG-TS verification failed for " + input.u8string());
        if (out_stats) *out_stats = st;
        return false;
    }

    in.close();
    if (!tf.commit_closed(err)) {
        msg.report(MessageLevel::error, err + ": " + output.u8string());
        if (out_stats) *out_stats = st;
        return false;
    }

    st.status = Status::ok;
    st.ts_null_packets_stripped = null_pkts;
    st.output_bytes = written_pkts * kTsPacketSize;
    if (out_stats) *out_stats = st;
    return true;
}

bool verify_mpegts_equal(const std::filesystem::path& a,
                         const std::filesystem::path& b,
                         Messages& msg) {
    std::ifstream fa(a, std::ios::binary | std::ios::ate);
    std::ifstream fb(b, std::ios::binary | std::ios::ate);
    if (!fa || !fb) {
        msg.report(MessageLevel::error, "verify_equal: cannot open MPEG-TS files");
        return false;
    }
    const std::streampos epa = fa.tellg();
    const std::streampos epb = fb.tellg();
    if (epa <= 0 || epb <= 0) return false;
    const uint64_t sza = static_cast<uint64_t>(epa);
    const uint64_t szb = static_cast<uint64_t>(epb);
    if ((sza % kTsPacketSize) != 0u || (szb % kTsPacketSize) != 0u) return false;
    fa.seekg(0);
    fb.seekg(0);

    struct TsStream {
        std::ifstream& in;
        uint64_t rem = 0;
        std::vector<uint8_t> buf;
        std::size_t idx = 0;
        std::size_t count = 0;
        bool sync_ok = true;

        explicit TsStream(std::ifstream& f, uint64_t total)
            : in(f), rem(total), buf(kTsBatchPackets * kTsPacketSize) {}

        const uint8_t* next_non_null() {
            while (true) {
                if (idx >= count) {
                    if (rem == 0u) return nullptr;
                    const std::size_t chunk = static_cast<std::size_t>(std::min<uint64_t>(rem, buf.size()));
                    in.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(chunk));
                    if (!in || in.gcount() != static_cast<std::streamsize>(chunk)) {
                        sync_ok = false;
                        return nullptr;
                    }
                    rem -= chunk;
                    idx = 0;
                    count = chunk / kTsPacketSize;
                }
                const uint8_t* p = buf.data() + (idx++) * kTsPacketSize;
                if (p[0] != 0x47u) {
                    sync_ok = false;
                    return nullptr;
                }
                if (is_strippable_null_packet(p)) continue;
                return p;
            }
        }
    };

    TsStream sa(fa, sza);
    TsStream sb(fb, szb);
    uint64_t matched = 0;
    while (true) {
        const uint8_t* pa = sa.next_non_null();
        const uint8_t* pb = sb.next_non_null();
        if (!sa.sync_ok || !sb.sync_ok) return false;
        if (!pa && !pb) return matched > 0u;
        if (!pa || !pb) return false;
        if (std::memcmp(pa, pb, kTsPacketSize) != 0) return false;
        ++matched;
    }
}

} // namespace vidclean::detail
