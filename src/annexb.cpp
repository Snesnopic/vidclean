#include "annexb.hpp"
#include "codec_clean.hpp"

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

constexpr std::size_t kProbeBytes = 256u * 1024u;
constexpr std::size_t kReadChunkBytes = 1024u * 1024u;
constexpr std::size_t kMaxNalBytes = 64u * 1024u * 1024u;

struct StartCode {
    std::size_t pos = 0;
    std::size_t len = 0; // 3 or 4
};

// locate next 00 00 01 or 00 00 00 01 start code at or after from_pos
bool find_start_code(const uint8_t* data, std::size_t len, std::size_t from_pos, StartCode& out) {
    if (len < 3u || from_pos + 3u > len) return false;
    for (std::size_t i = from_pos; i + 3u <= len; ++i) {
        if (data[i] != 0x00u) continue;
        if (data[i + 1u] != 0x00u) continue;
        if (data[i + 2u] == 0x01u) {
            if (i > from_pos && data[i - 1u] == 0x00u) {
                out.pos = i - 1u;
                out.len = 4u;
            } else {
                out.pos = i;
                out.len = 3u;
            }
            return true;
        }
        if (i + 3u < len && data[i + 2u] == 0x00u && data[i + 3u] == 0x01u) {
            out.pos = i;
            out.len = 4u;
            return true;
        }
    }
    return false;
}

// streaming annex-b nal reader with bounded memory
class AnnexbReader {
public:
    explicit AnnexbReader(std::ifstream& in) : in_(in) {
        buf_.reserve(kReadChunkBytes * 2u);
    }

    bool init() {
        fill();
        if (buf_.size() < 4u) return false;
        if (buf_[0] == 0x00u && buf_[1] == 0x00u && buf_[2] == 0x01u) {
            cur_sc_len_ = 3u;
            return true;
        }
        if (buf_[0] == 0x00u && buf_[1] == 0x00u && buf_[2] == 0x00u && buf_[3] == 0x01u) {
            cur_sc_len_ = 4u;
            return true;
        }
        return false;
    }

    // reads next [start_code + nal_bytes] into out_raw; returns false at eof or on oversized nal
    bool next_nal(std::vector<uint8_t>& out_raw, std::size_t& out_sc_len, bool& out_error) {
        out_raw.clear();
        out_sc_len = 0;
        out_error = false;
        if (pos_ >= buf_.size()) return false;

        std::size_t search_from = pos_ + cur_sc_len_;
        while (true) {
            StartCode next_sc;
            if (find_start_code(buf_.data(), buf_.size(), search_from, next_sc)) {
                out_sc_len = cur_sc_len_;
                out_raw.assign(buf_.begin() + static_cast<std::ptrdiff_t>(pos_),
                               buf_.begin() + static_cast<std::ptrdiff_t>(next_sc.pos));
                pos_ = next_sc.pos;
                cur_sc_len_ = next_sc.len;
                compact_if_needed();
                return true;
            }
            if (eof_) {
                out_sc_len = cur_sc_len_;
                out_raw.assign(buf_.begin() + static_cast<std::ptrdiff_t>(pos_), buf_.end());
                pos_ = buf_.size();
                return !out_raw.empty();
            }
            const std::size_t prev_end = buf_.size();
            fill();
            if (buf_.size() - pos_ > kMaxNalBytes) {
                out_error = true;
                return false;
            }
            // backtrack 3 bytes so a start code split across read boundaries is never missed
            search_from = (prev_end > pos_ + cur_sc_len_ + 3u)
                ? (prev_end - 3u)
                : (pos_ + cur_sc_len_);
        }
    }

private:
    void compact_if_needed() {
        if (pos_ >= kReadChunkBytes) {
            buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(pos_));
            pos_ = 0;
        }
    }

    void fill() {
        if (eof_) return;
        compact_if_needed();
        const std::size_t old_sz = buf_.size();
        buf_.resize(old_sz + kReadChunkBytes);
        in_.read(reinterpret_cast<char*>(buf_.data() + old_sz), static_cast<std::streamsize>(kReadChunkBytes));
        const std::streamsize got = in_.gcount();
        buf_.resize(old_sz + static_cast<std::size_t>(got));
        if (got < static_cast<std::streamsize>(kReadChunkBytes)) eof_ = true;
    }

    std::ifstream& in_;
    std::vector<uint8_t> buf_;
    std::size_t pos_ = 0;
    std::size_t cur_sc_len_ = 0;
    bool eof_ = false;
};

} // namespace

ContainerFormat detect_annexb_format(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return ContainerFormat::unknown;

    std::vector<uint8_t> buf(kProbeBytes);
    in.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(buf.size()));
    const std::streamsize got = in.gcount();
    if (got < 8) return ContainerFormat::unknown;
    buf.resize(static_cast<std::size_t>(got));

    std::size_t cur_sc_len = 0;
    if (buf[0] == 0x00u && buf[1] == 0x00u && buf[2] == 0x01u) cur_sc_len = 3u;
    else if (buf[0] == 0x00u && buf[1] == 0x00u && buf[2] == 0x00u && buf[3] == 0x01u) cur_sc_len = 4u;
    else return ContainerFormat::unknown;

    bool all_zero_forbidden = true;
    bool all_valid_hevc_hdr = true;
    bool h264_sps = false;
    bool h264_pps = false;
    bool h264_bad_type = false;
    bool hevc_vps = false;
    bool hevc_sps = false;
    bool hevc_pps = false;
    bool hevc_bad_type = false;

    std::size_t pos = 0;
    std::size_t nals = 0;
    while (pos < buf.size() && nals < 64u) {
        StartCode next_sc;
        const bool has_next = find_start_code(buf.data(), buf.size(), pos + cur_sc_len, next_sc);
        const std::size_t end = has_next ? next_sc.pos : buf.size();
        const std::size_t nal_start = pos + cur_sc_len;
        if (nal_start >= end) return ContainerFormat::unknown;

        const uint8_t* nal = buf.data() + nal_start;
        const std::size_t nlen = end - nal_start;
        if ((nal[0] & 0x80u) != 0u) {
            all_zero_forbidden = false;
            break;
        }

        const uint8_t h264_nt = static_cast<uint8_t>(nal[0] & 0x1Fu);
        if (h264_nt == 0u || h264_nt >= 24u) h264_bad_type = true;
        if (h264_nt == 7u && is_valid_h264_sps_header(nal, nlen)) h264_sps = true;
        if (h264_nt == 8u && nlen >= 2u) h264_pps = true;

        if (!is_valid_hevc_nal_header(nal, nlen)) {
            all_valid_hevc_hdr = false;
        } else {
            const uint8_t hevc_nt = static_cast<uint8_t>((static_cast<unsigned>(nal[0]) >> 1u) & 0x3Fu);
            if (hevc_nt > 40u) hevc_bad_type = true;
            if (hevc_nt == 32u && nlen >= 6u) hevc_vps = true;
            if (hevc_nt == 33u && nlen >= 6u) hevc_sps = true;
            if (hevc_nt == 34u && nlen >= 3u) hevc_pps = true;
        }

        ++nals;
        if (!has_next) break;
        pos = next_sc.pos;
        cur_sc_len = next_sc.len;
    }

    if (!all_zero_forbidden || nals < 2u) return ContainerFormat::unknown;
    const bool is_hevc = all_valid_hevc_hdr && !hevc_bad_type && hevc_sps && hevc_pps && (hevc_vps || !h264_sps);
    const bool is_h264 = !h264_bad_type && h264_sps && h264_pps;
    if (is_hevc && !is_h264) return ContainerFormat::annexb_hevc;
    if (is_h264 && !is_hevc) return ContainerFormat::annexb_h264;
    if (is_hevc && hevc_vps) return ContainerFormat::annexb_hevc;
    return ContainerFormat::unknown;
}

bool clean_annexb_file(const std::filesystem::path& input,
                       const std::filesystem::path& output,
                       bool is_hevc,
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
    in.seekg(0);

    AnnexbReader reader(in);
    if (!reader.init()) {
        msg.report(MessageLevel::warning, "invalid Annex-B start code: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }

    Stats st;
    st.status = Status::error;
    st.format = is_hevc ? ContainerFormat::annexb_hevc : ContainerFormat::annexb_h264;
    st.input_bytes = file_size;
    st.video_tracks = 1;

    TempFile tf;
    std::string err;
    if (!tf.create(output, err)) {
        msg.report(MessageLevel::error, err + ": " + output.u8string());
        if (out_stats) *out_stats = st;
        return false;
    }

    std::vector<uint8_t> raw;
    std::vector<uint8_t> cleaned_sei;
    std::size_t sc_len = 0;
    bool read_err = false;
    uint64_t written = 0;
    bool promote_next_to_sc4 = false;
    static constexpr uint8_t kSc4[4] = {0x00u, 0x00u, 0x00u, 0x01u};

    auto write_nal_with_sc = [&](const uint8_t* sc_ptr, std::size_t cur_sc_len,
                                 const uint8_t* payload_ptr, std::size_t payload_len) -> bool {
        if (promote_next_to_sc4) {
            promote_next_to_sc4 = false;
            if (cur_sc_len == 3u) {
                if (!tf.write(kSc4, 4u) || !tf.write(payload_ptr, payload_len)) return false;
                written += 4u + payload_len;
                if (st.aud_saved_bytes > 0u) --st.aud_saved_bytes;
                return true;
            }
        }
        if (!tf.write(sc_ptr, cur_sc_len) || !tf.write(payload_ptr, payload_len)) return false;
        written += cur_sc_len + payload_len;
        return true;
    };

    while (reader.next_nal(raw, sc_len, read_err)) {
        st.samples_total++;
        const std::size_t nlen = raw.size() - sc_len;
        const uint8_t* nal = raw.data() + sc_len;
        const std::size_t min_hdr = is_hevc ? 2u : 1u;

        if (nlen < min_hdr || (nal[0] & 0x80u) != 0u || (is_hevc && (nal[1] & 0x07u) == 0u)) {
            st.samples_skipped++;
            if (!write_nal_with_sc(raw.data(), sc_len, nal, nlen)) {
                msg.report(MessageLevel::error, "write failed: " + output.u8string());
                if (out_stats) *out_stats = st;
                return false;
            }
            continue;
        }

        const uint8_t nt = is_hevc ? static_cast<uint8_t>((static_cast<unsigned>(nal[0]) >> 1u) & 0x3Fu)
                                   : static_cast<uint8_t>(nal[0] & 0x1Fu);
        const bool is_aud = is_hevc ? (nt == 35u) : (nt == 9u);
        const bool is_sei = is_hevc ? (nt == 39u || nt == 40u) : (nt == 6u);

        if (cfg.strip_filler && is_valid_filler_nal(nal, nlen, is_hevc)) {
            st.samples_shrunk++;
            st.filler_saved_bytes += raw.size();
            continue;
        }
        if (cfg.strip_annexb_aud && is_aud) {
            st.samples_shrunk++;
            st.aud_saved_bytes += raw.size();
            promote_next_to_sc4 = true;
            continue;
        }
        if (cfg.strip_filler && is_sei) {
            bool dropped_all = false;
            if (clean_sei_nal(nal, nlen, is_hevc, cleaned_sei, dropped_all)) {
                st.samples_shrunk++;
                if (dropped_all) {
                    st.sei_filler_saved_bytes += raw.size();
                    continue;
                }
                st.sei_filler_saved_bytes += (nlen - cleaned_sei.size());
                if (!write_nal_with_sc(raw.data(), sc_len, cleaned_sei.data(), cleaned_sei.size())) {
                    msg.report(MessageLevel::error, "write failed: " + output.u8string());
                    if (out_stats) *out_stats = st;
                    return false;
                }
                continue;
            }
        }

        if (!write_nal_with_sc(raw.data(), sc_len, nal, nlen)) {
            msg.report(MessageLevel::error, "write failed: " + output.u8string());
            if (out_stats) *out_stats = st;
            return false;
        }
    }

    if (read_err) {
        msg.report(MessageLevel::warning, "oversized or malformed Annex-B NAL: " + input.u8string());
        st.status = Status::skipped;
        if (out_stats) *out_stats = st;
        return false;
    }

    if (written == 0u || written >= file_size) {
        st.status = Status::unchanged;
        st.output_bytes = file_size;
        st.samples_shrunk = 0;
        st.filler_saved_bytes = 0;
        st.sei_filler_saved_bytes = 0;
        st.aud_saved_bytes = 0;
        std::error_code eq_ec;
        const bool same = (input == output) || std::filesystem::equivalent(input, output, eq_ec);
        if (!same) {
            in.close();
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

    if (!tf.flush_and_close(err)) {
        msg.report(MessageLevel::error, err + ": " + output.u8string());
        if (out_stats) *out_stats = st;
        return false;
    }

    if (cfg.verify && !verify_annexb_equal(input, tf.path(), is_hevc, msg)) {
        msg.report(MessageLevel::error, "internal Annex-B verification failed for " + input.u8string());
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
    st.output_bytes = written;
    if (out_stats) *out_stats = st;
    return true;
}

bool verify_annexb_equal(const std::filesystem::path& a,
                         const std::filesystem::path& b,
                         bool is_hevc,
                         Messages& msg) {
    std::ifstream fa(a, std::ios::binary);
    std::ifstream fb(b, std::ios::binary);
    if (!fa || !fb) {
        msg.report(MessageLevel::error, "verify_equal: cannot open Annex-B files");
        return false;
    }
    AnnexbReader ra(fa);
    AnnexbReader rb(fb);
    if (!ra.init() || !rb.init()) return false;

    auto next_kept = [&](AnnexbReader& r, std::vector<uint8_t>& out_nal, uint8_t& out_type,
                         bool& out_valid, bool& out_err) -> bool {
        std::vector<uint8_t> raw;
        std::size_t sc = 0;
        while (r.next_nal(raw, sc, out_err)) {
            const std::size_t nlen = raw.size() - sc;
            const uint8_t* p = raw.data() + sc;
            const std::size_t min_hdr = is_hevc ? 2u : 1u;
            if (nlen >= min_hdr && (p[0] & 0x80u) == 0u && (!is_hevc || (p[1] & 0x07u) != 0u)) {
                const uint8_t nt = is_hevc ? static_cast<uint8_t>((static_cast<unsigned>(p[0]) >> 1u) & 0x3Fu)
                                           : static_cast<uint8_t>(p[0] & 0x1Fu);
                if (is_valid_filler_nal(p, nlen, is_hevc)) continue;
                if (is_hevc ? (nt == 35u) : (nt == 9u)) continue;
                if ((is_hevc ? (nt == 39u || nt == 40u) : (nt == 6u)) &&
                    is_pure_filler_sei_nal(p, nlen, is_hevc)) {
                    continue;
                }
                out_nal.assign(p, p + nlen);
                out_type = nt;
                out_valid = true;
                return true;
            }
            out_nal.assign(p, p + nlen);
            out_type = 0xFFu;
            out_valid = false;
            return true;
        }
        return false;
    };

    std::vector<uint8_t> na, nb;
    uint8_t ta = 0, tb = 0;
    bool va = false, vb = false;
    bool ea = false, eb = false;
    uint64_t kept_cnt = 0;

    while (true) {
        const bool ha = next_kept(ra, na, ta, va, ea);
        const bool hb = next_kept(rb, nb, tb, vb, eb);
        if (ea || eb) return false;
        if (!ha && !hb) return kept_cnt > 0u;
        if (ha != hb || va != vb || ta != tb) return false;
        ++kept_cnt;
        const bool is_sei = va && (is_hevc ? (ta == 39u || ta == 40u) : (ta == 6u));
        if (is_sei) {
            if (!verify_sei_nals_equal(na.data(), na.size(), nb.data(), nb.size(), is_hevc)) return false;
        } else {
            if (na != nb) return false;
        }
    }
}

} // namespace vidclean::detail
