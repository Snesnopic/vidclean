#include "codec_clean.hpp"
#include "io_util.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <set>
#include <vector>

namespace vidclean::detail {

namespace {

class ExpGolombReader {
public:
    ExpGolombReader(const uint8_t* d, std::size_t n) : data_(d), total_bits_(n * 8u) {}

    bool read_bits(unsigned count, uint32_t& out) {
        if (count > 32u || pos_ + count > total_bits_) return false;
        uint32_t v = 0;
        for (unsigned i = 0; i < count; ++i) {
            const std::size_t p = pos_++;
            const uint32_t bit = (static_cast<uint32_t>(data_[p >> 3u]) >> (7u - (p & 7u))) & 1u;
            v = (v << 1u) | bit;
        }
        out = v;
        return true;
    }

    bool read_ue(uint32_t& out) {
        unsigned zeros = 0;
        while (pos_ < total_bits_) {
            const std::size_t p = pos_++;
            const uint32_t bit = (static_cast<uint32_t>(data_[p >> 3u]) >> (7u - (p & 7u))) & 1u;
            if (bit != 0u) break;
            ++zeros;
            if (zeros > 31u) return false;
            if (pos_ >= total_bits_) return false;
        }
        if (zeros == 0u) {
            out = 0;
            return true;
        }
        uint32_t suffix = 0;
        if (!read_bits(zeros, suffix)) return false;
        if (zeros == 31u && suffix > 0u) return false;
        out = ((1u << zeros) - 1u) + suffix;
        return true;
    }

private:
    const uint8_t* data_ = nullptr;
    std::size_t total_bits_ = 0;
    std::size_t pos_ = 0;
};

// remove emulation prevention 0x03 bytes from nal body (strict check)
bool nal_to_rbsp(const uint8_t* body, std::size_t len, std::vector<uint8_t>& rbsp) {
    rbsp.clear();
    rbsp.reserve(len);
    unsigned zeros = 0;
    for (std::size_t i = 0; i < len; ++i) {
        const uint8_t b = body[i];
        if (zeros >= 2u) {
            if (b == 0x03u) {
                if (i + 1u < len && body[i + 1u] > 0x03u) return false;
                zeros = 0;
                continue;
            }
            if (b <= 0x02u) return false;
        }
        rbsp.push_back(b);
        zeros = (b == 0x00u) ? (zeros + 1u) : 0u;
    }
    return true;
}

void rbsp_to_nal(const uint8_t* hdr, std::size_t hdr_len,
                 const std::vector<uint8_t>& rbsp, std::vector<uint8_t>& out) {
    out.clear();
    out.reserve(hdr_len + rbsp.size() + 8u);
    out.insert(out.end(), hdr, hdr + hdr_len);
    unsigned zeros = 0;
    for (uint8_t b : rbsp) {
        if (zeros >= 2u && b <= 0x03u) {
            out.push_back(0x03u);
            zeros = 0;
        }
        out.push_back(b);
        zeros = (b == 0x00u) ? (zeros + 1u) : 0u;
    }
}

struct SeiMsg {
    uint32_t type = 0;
    std::size_t offset = 0;
    std::size_t size = 0;
};

bool parse_sei_messages(const std::vector<uint8_t>& rbsp, std::vector<SeiMsg>& msgs) {
    msgs.clear();
    // locate byte-aligned rbsp_trailing_bits (0x80 followed by optional trailing 0x00 bytes)
    std::size_t end = rbsp.size();
    while (end > 0u && rbsp[end - 1u] == 0x00u) --end;
    if (end == 0u || rbsp[end - 1u] != 0x80u) return false;
    const std::size_t body_end = end - 1u;

    std::size_t pos = 0;
    while (pos < body_end) {
        uint64_t ptype = 0;
        while (pos < body_end && rbsp[pos] == 0xFFu) {
            ptype += 255u;
            ++pos;
            if (ptype > 0xFFFFFFu) return false;
        }
        if (pos >= body_end) return false;
        ptype += rbsp[pos++];

        uint64_t psize = 0;
        while (pos < body_end && rbsp[pos] == 0xFFu) {
            psize += 255u;
            ++pos;
            if (psize > body_end) return false;
        }
        if (pos >= body_end) return false;
        psize += rbsp[pos++];

        if (psize > body_end - pos) return false;
        SeiMsg m;
        m.type = static_cast<uint32_t>(ptype);
        m.offset = pos;
        m.size = static_cast<std::size_t>(psize);
        msgs.push_back(m);
        pos += m.size;
    }
    return pos == body_end;
}

bool is_valid_filler_sei_msg(const std::vector<uint8_t>& rbsp, const SeiMsg& m) {
    // itu-t h.264/h.265 annex d: payloadType == 3 is filler_payload (all 0xFF bytes)
    if (m.type != 3u) return false;
    for (std::size_t i = 0; i < m.size; ++i) {
        if (rbsp[m.offset + i] != 0xFFu) return false;
    }
    return true;
}

void append_sei_ff_coded(std::vector<uint8_t>& dst, std::size_t val) {
    while (val >= 255u) {
        dst.push_back(0xFFu);
        val -= 255u;
    }
    dst.push_back(static_cast<uint8_t>(val));
}

bool parse_h264_sps_id(const uint8_t* nal, std::size_t len, uint32_t& id_out) {
    if (len < 5u || (nal[0] & 0x80u) != 0u || (nal[0] & 0x1Fu) != 7u) return false;
    std::vector<uint8_t> rbsp;
    if (!nal_to_rbsp(nal + 1, len - 1u, rbsp) || rbsp.size() < 4u) return false;
    ExpGolombReader br(rbsp.data() + 3, rbsp.size() - 3u);
    return br.read_ue(id_out) && id_out <= 31u;
}

bool parse_h264_pps_id(const uint8_t* nal, std::size_t len, uint32_t& id_out) {
    if (len < 2u || (nal[0] & 0x80u) != 0u || (nal[0] & 0x1Fu) != 8u) return false;
    std::vector<uint8_t> rbsp;
    if (!nal_to_rbsp(nal + 1, len - 1u, rbsp) || rbsp.empty()) return false;
    ExpGolombReader br(rbsp.data(), rbsp.size());
    return br.read_ue(id_out) && id_out <= 255u;
}

bool matches_config_set(const uint8_t* nal, std::size_t len,
                        const std::vector<std::vector<uint8_t>>& config_sets) {
    for (const auto& cs : config_sets) {
        if (cs.size() == len && (len == 0u || std::memcmp(cs.data(), nal, len) == 0)) {
            return true;
        }
    }
    return false;
}

bool is_param_set_nal(VideoCodec codec, uint8_t nal_type) {
    if (codec == VideoCodec::h264) return nal_type == 7u || nal_type == 8u;
    if (codec == VideoCodec::hevc) return nal_type == 32u || nal_type == 33u || nal_type == 34u;
    return false;
}

bool is_valid_av1_padding_payload(const uint8_t* payload, std::size_t len) {
    if (len == 0u) return true;
    if (!payload) return false;
    std::size_t i = 0;
    while (i < len && payload[i] == 0x00u) ++i;
    if (i == len) return true;
    if (payload[i] != 0x80u) return false;
    ++i;
    while (i < len) {
        if (payload[i] != 0x00u) return false;
        ++i;
    }
    return true;
}

bool is_aud_nal(VideoCodec codec, uint8_t nal_type) {
    if (codec == VideoCodec::h264) return nal_type == 9u;
    if (codec == VideoCodec::hevc) return nal_type == 35u;
    return false;
}

bool is_sei_nal(VideoCodec codec, uint8_t nal_type) {
    if (codec == VideoCodec::h264) return nal_type == 6u;
    if (codec == VideoCodec::hevc) return nal_type == 39u || nal_type == 40u;
    return false;
}

struct ParsedNal {
    const uint8_t* ptr = nullptr;
    std::size_t len = 0;
    uint8_t type = 0;
    uint8_t layer_id = 0;
};

bool parse_length_prefixed_nals(const uint8_t* sample, std::size_t size,
                                VideoCodec codec, uint8_t nal_length_size,
                                std::vector<ParsedNal>& out) {
    out.clear();
    if (nal_length_size < 1u || nal_length_size > 4u || size == 0u) return false;
    const std::size_t hdr_min = (codec == VideoCodec::hevc) ? 2u : 1u;
    std::size_t pos = 0;
    while (pos < size) {
        if (size - pos < nal_length_size) return false;
        const uint32_t nlen = read_be_n(sample + pos, nal_length_size);
        pos += nal_length_size;
        if (nlen < hdr_min || nlen > size - pos) return false;
        const uint8_t* p = sample + pos;
        if ((p[0] & 0x80u) != 0u) return false;
        ParsedNal n;
        n.ptr = p;
        n.len = nlen;
        if (codec == VideoCodec::hevc) {
            if ((p[1] & 0x07u) == 0u) return false;
            n.type = static_cast<uint8_t>((static_cast<unsigned>(p[0]) >> 1u) & 0x3Fu);
            n.layer_id = static_cast<uint8_t>(((static_cast<unsigned>(p[0]) & 1u) << 5u) |
                                              (static_cast<unsigned>(p[1]) >> 3u));
        } else {
            n.type = static_cast<uint8_t>(p[0] & 0x1Fu);
            n.layer_id = 0;
        }
        out.push_back(n);
        pos += nlen;
    }
    return pos == size && !out.empty();
}

struct ParsedObu {
    uint8_t header = 0;
    bool has_ext = false;
    uint8_t ext = 0;
    bool has_size = false;
    uint8_t type = 0;
    std::size_t start = 0;
    std::size_t total_size = 0;
    std::size_t leb_bytes = 0;
    const uint8_t* payload = nullptr;
    std::size_t payload_size = 0;
};

bool parse_av1_sample_obus(const uint8_t* sample, std::size_t size, std::vector<ParsedObu>& out) {
    out.clear();
    if (size == 0u) return false;
    std::size_t pos = 0;
    while (pos < size) {
        ParsedObu o;
        o.start = pos;
        o.header = sample[pos++];
        if ((o.header & 0x80u) != 0u) return false; // obu_forbidden_bit must be 0
        const unsigned hdr_u = static_cast<unsigned>(o.header);
        o.type = static_cast<uint8_t>((hdr_u >> 3u) & 0x0Fu);
        o.has_ext = ((hdr_u >> 2u) & 1u) != 0u;
        o.has_size = ((hdr_u >> 1u) & 1u) != 0u;
        if (o.has_ext) {
            if (pos >= size) return false;
            o.ext = sample[pos++];
        }
        if (o.has_size) {
            uint64_t sz = 0;
            std::size_t lb = 0;
            if (!read_leb128(sample, size, pos, sz, lb)) return false;
            if (sz > size - pos) return false;
            o.leb_bytes = lb;
            o.payload = sample + pos;
            o.payload_size = static_cast<std::size_t>(sz);
            pos += o.payload_size;
        } else {
            o.leb_bytes = 0;
            o.payload = sample + pos;
            o.payload_size = size - pos;
            pos = size;
        }
        o.total_size = pos - o.start;
        out.push_back(o);
    }
    return pos == size && !out.empty();
}

} // namespace

bool parse_avcc(const uint8_t* data, std::size_t len, bool is_avc1_like, CodecConfigInfo& out) {
    out = {};
    if (len < 7u || data[0] != 1u) return false;
    out.codec = VideoCodec::h264;
    out.nal_length_size = static_cast<uint8_t>((data[4] & 0x03u) + 1u);
    const std::size_t num_sps = data[5] & 0x1Fu;
    std::size_t pos = 6u;

    std::set<uint32_t> sps_ids;
    std::set<uint32_t> pps_ids;
    bool unique_ids = true;

    for (std::size_t i = 0; i < num_sps; ++i) {
        if (pos + 2u > len) return false;
        const uint16_t nlen = read_be16(data + pos);
        pos += 2u;
        if (nlen == 0u || pos + nlen > len) return false;
        if ((data[pos] & 0x80u) != 0u || (data[pos] & 0x1Fu) != 7u) return false;
        uint32_t sid = 0;
        if (!parse_h264_sps_id(data + pos, nlen, sid) || !sps_ids.insert(sid).second) {
            unique_ids = false;
        }
        out.param_sets.emplace_back(data + pos, data + pos + nlen);
        pos += nlen;
    }

    if (pos >= len) return false;
    const std::size_t num_pps = data[pos++];
    for (std::size_t i = 0; i < num_pps; ++i) {
        if (pos + 2u > len) return false;
        const uint16_t nlen = read_be16(data + pos);
        pos += 2u;
        if (nlen == 0u || pos + nlen > len) return false;
        if ((data[pos] & 0x80u) != 0u || (data[pos] & 0x1Fu) != 8u) return false;
        uint32_t pid = 0;
        if (!parse_h264_pps_id(data + pos, nlen, pid) || !pps_ids.insert(pid).second) {
            unique_ids = false;
        }
        out.param_sets.emplace_back(data + pos, data + pos + nlen);
        pos += nlen;
    }

    // only strip redundant in-band param sets on avc1/avc2 (never avc3/avc4) with unambiguous config ids
    out.allow_dup_param_strip = is_avc1_like && unique_ids && !out.param_sets.empty();
    return true;
}

bool parse_hvcc(const uint8_t* data, std::size_t len, bool is_hvc1_like, CodecConfigInfo& out) {
    out = {};
    if (len < 23u || data[0] != 1u) return false;
    out.codec = VideoCodec::hevc;
    out.nal_length_size = static_cast<uint8_t>((data[21] & 0x03u) + 1u);
    const std::size_t num_arrays = data[22];
    std::size_t pos = 23u;

    std::size_t vps_cnt = 0;
    std::size_t sps_cnt = 0;
    std::size_t pps_cnt = 0;
    for (std::size_t a = 0; a < num_arrays; ++a) {
        if (pos + 3u > len) return false;
        const uint8_t ntype = static_cast<uint8_t>(data[pos] & 0x3Fu);
        const uint16_t count = read_be16(data + pos + 1u);
        pos += 3u;
        for (uint16_t i = 0; i < count; ++i) {
            if (pos + 2u > len) return false;
            const uint16_t nlen = read_be16(data + pos);
            pos += 2u;
            if (nlen < 2u || pos + nlen > len) return false;
            if (ntype == 32u || ntype == 33u || ntype == 34u) {
                if ((data[pos] & 0x80u) != 0u ||
                    ((static_cast<unsigned>(data[pos]) >> 1u) & 0x3Fu) != ntype) {
                    return false;
                }
                if (ntype == 32u) ++vps_cnt;
                else if (ntype == 33u) ++sps_cnt;
                else if (ntype == 34u) ++pps_cnt;
                out.param_sets.emplace_back(data + pos, data + pos + nlen);
            }
            pos += nlen;
        }
    }

    // only strip redundant in-band param sets on hvc1 (never hev1) with unambiguous single config sets
    out.allow_dup_param_strip = is_hvc1_like && !out.param_sets.empty() &&
                                vps_cnt <= 1u && sps_cnt <= 1u && pps_cnt <= 1u;
    return true;
}

bool parse_av1c(const uint8_t* data, std::size_t len, CodecConfigInfo& out) {
    out = {};
    if (len < 4u) return false;
    if ((data[0] & 0x80u) == 0u || (data[0] & 0x7Fu) != 1u) return false;
    out.codec = VideoCodec::av1;
    out.nal_length_size = 0;
    out.allow_dup_param_strip = false;
    return true;
}

bool clean_sei_nal(const uint8_t* nal, std::size_t len, bool is_hevc,
                   std::vector<uint8_t>& out_nal, bool& out_dropped_all) {
    out_nal.clear();
    out_dropped_all = false;
    const std::size_t hdr_len = is_hevc ? 2u : 1u;
    if (len <= hdr_len) return false;

    std::vector<uint8_t> rbsp;
    if (!nal_to_rbsp(nal + hdr_len, len - hdr_len, rbsp)) return false;

    std::vector<SeiMsg> msgs;
    if (!parse_sei_messages(rbsp, msgs)) return false;

    bool dropped_any = false;
    std::vector<SeiMsg> kept;
    kept.reserve(msgs.size());
    for (const auto& m : msgs) {
        if (is_valid_filler_sei_msg(rbsp, m)) {
            dropped_any = true;
        } else {
            kept.push_back(m);
        }
    }
    if (!dropped_any) return false;

    if (kept.empty()) {
        out_dropped_all = true;
        return true;
    }

    std::vector<uint8_t> new_rbsp;
    new_rbsp.reserve(rbsp.size());
    for (const auto& m : kept) {
        append_sei_ff_coded(new_rbsp, m.type);
        append_sei_ff_coded(new_rbsp, m.size);
        new_rbsp.insert(new_rbsp.end(),
                        rbsp.begin() + static_cast<std::ptrdiff_t>(m.offset),
                        rbsp.begin() + static_cast<std::ptrdiff_t>(m.offset + m.size));
    }
    new_rbsp.push_back(0x80u);

    rbsp_to_nal(nal, hdr_len, new_rbsp, out_nal);
    if (out_nal.size() >= len) {
        out_nal.clear();
        return false;
    }
    return true;
}

bool is_pure_filler_sei_nal(const uint8_t* nal, std::size_t len, bool is_hevc) {
    const std::size_t hdr_len = is_hevc ? 2u : 1u;
    if (len <= hdr_len) return false;
    std::vector<uint8_t> rbsp;
    if (!nal_to_rbsp(nal + hdr_len, len - hdr_len, rbsp)) return false;
    std::vector<SeiMsg> msgs;
    if (!parse_sei_messages(rbsp, msgs) || msgs.empty()) return false;
    for (const auto& m : msgs) {
        if (!is_valid_filler_sei_msg(rbsp, m)) return false;
    }
    return true;
}

bool is_valid_filler_nal(const uint8_t* nal, std::size_t len, bool is_hevc) {
    const std::size_t hdr_len = is_hevc ? 2u : 1u;
    if (!nal || len <= hdr_len) return false;
    if ((nal[0] & 0x80u) != 0u) return false;
    if (is_hevc) {
        if ((nal[1] & 0x07u) == 0u) return false;
        const uint8_t nt = static_cast<uint8_t>((static_cast<unsigned>(nal[0]) >> 1u) & 0x3Fu);
        if (nt != 38u) return false;
    } else {
        const uint8_t nt = static_cast<uint8_t>(nal[0] & 0x1Fu);
        if (nt != 12u) return false;
    }
    std::size_t i = hdr_len;
    while (i < len && nal[i] == 0xFFu) ++i;
    if (i >= len || nal[i] != 0x80u) return false;
    ++i;
    while (i < len) {
        if (nal[i] != 0x00u) return false;
        ++i;
    }
    return true;
}

bool verify_sei_nals_equal(const uint8_t* a, std::size_t a_len,
                           const uint8_t* b, std::size_t b_len,
                           bool is_hevc) {
    if (a_len == b_len && (a_len == 0u || std::memcmp(a, b, a_len) == 0)) return true;
    const std::size_t hdr_len = is_hevc ? 2u : 1u;
    if (a_len <= hdr_len || b_len <= hdr_len) return false;
    if (std::memcmp(a, b, hdr_len) != 0) return false;

    std::vector<uint8_t> ra, rb;
    if (!nal_to_rbsp(a + hdr_len, a_len - hdr_len, ra) ||
        !nal_to_rbsp(b + hdr_len, b_len - hdr_len, rb)) {
        return false;
    }
    std::vector<SeiMsg> ma, mb;
    if (!parse_sei_messages(ra, ma) || !parse_sei_messages(rb, mb)) return false;

    std::vector<SeiMsg> ka, kb;
    for (const auto& m : ma) if (!is_valid_filler_sei_msg(ra, m)) ka.push_back(m);
    for (const auto& m : mb) if (!is_valid_filler_sei_msg(rb, m)) kb.push_back(m);
    if (ka.size() != kb.size()) return false;
    for (std::size_t i = 0; i < ka.size(); ++i) {
        if (ka[i].type != kb[i].type || ka[i].size != kb[i].size) return false;
        if (ka[i].size > 0u &&
            std::memcmp(ra.data() + ka[i].offset, rb.data() + kb[i].offset, ka[i].size) != 0) {
            return false;
        }
    }
    return true;
}

bool is_valid_h264_sps_header(const uint8_t* nal, std::size_t len) {
    if (len < 4u || (nal[0] & 0x80u) != 0u || (nal[0] & 0x1Fu) != 7u) return false;
    const uint8_t profile = nal[1];
    const uint8_t level = nal[3];
    static constexpr uint8_t kProfiles[] = {
        44, 66, 77, 83, 86, 88, 100, 110, 118, 122, 128, 134, 135, 138, 139, 244
    };
    bool ok_prof = false;
    for (uint8_t p : kProfiles) if (p == profile) { ok_prof = true; break; }
    if (!ok_prof) return false;
    if (level < 9u || level > 62u) return false;
    uint32_t sps_id = 0;
    return parse_h264_sps_id(nal, len, sps_id);
}

bool is_valid_hevc_nal_header(const uint8_t* nal, std::size_t len) {
    if (len < 2u) return false;
    if ((nal[0] & 0x80u) != 0u) return false;
    return (nal[1] & 0x07u) != 0u;
}

bool sample_has_non_config_param_set(const uint8_t* sample, std::size_t size,
                                     VideoCodec codec, uint8_t nal_length_size,
                                     const std::vector<std::vector<uint8_t>>& config_param_sets) {
    if (codec != VideoCodec::h264 && codec != VideoCodec::hevc) return false;
    if (!sample || size == 0u) return false;
    std::vector<ParsedNal> nals;
    if (!parse_length_prefixed_nals(sample, size, codec, nal_length_size, nals)) return true;
    for (const auto& n : nals) {
        if (is_param_set_nal(codec, n.type)) {
            if (n.layer_id != 0u || !matches_config_set(n.ptr, n.len, config_param_sets)) {
                return true;
            }
        }
    }
    return false;
}

} // namespace vidclean::detail

namespace vidclean {

SampleResult clean_sample(const uint8_t* sample,
                          std::size_t size,
                          VideoCodec codec,
                          uint8_t nal_length_size,
                          const std::vector<std::vector<uint8_t>>& config_param_sets,
                          bool allow_dup_param_strip,
                          const Config& cfg) {
    SampleResult res;
    if (!sample || size == 0u) {
        return res;
    }

    if (codec == VideoCodec::h264 || codec == VideoCodec::hevc) {
        const bool is_hevc = (codec == VideoCodec::hevc);
        std::vector<detail::ParsedNal> nals;
        if (!detail::parse_length_prefixed_nals(sample, size, codec, nal_length_size, nals)) {
            res.param_set_modified = true;
            res.data.assign(sample, sample + size);
            return res;
        }
        res.parsed = true;

        std::vector<uint8_t> out;
        out.reserve(size);
        std::vector<uint8_t> cleaned_sei;
        bool modified_ps = false;

        for (const auto& n : nals) {
            const std::size_t unit_total = static_cast<std::size_t>(nal_length_size) + n.len;
            if (cfg.strip_filler && detail::is_valid_filler_nal(n.ptr, n.len, is_hevc)) {
                res.filler_saved_bytes += unit_total;
                continue;
            }
            if (cfg.strip_aud && detail::is_aud_nal(codec, n.type)) {
                res.aud_saved_bytes += unit_total;
                continue;
            }
            if (detail::is_param_set_nal(codec, n.type)) {
                const bool in_cfg = (n.layer_id == 0u) &&
                                    detail::matches_config_set(n.ptr, n.len, config_param_sets);
                if (!in_cfg) {
                    modified_ps = true;
                    res.param_set_modified = true;
                } else if (cfg.strip_dup_param_sets && allow_dup_param_strip && !modified_ps) {
                    res.dup_param_saved_bytes += unit_total;
                    continue;
                }
            }
            if (cfg.strip_filler && detail::is_sei_nal(codec, n.type)) {
                bool dropped_all = false;
                if (detail::clean_sei_nal(n.ptr, n.len, is_hevc, cleaned_sei, dropped_all)) {
                    if (dropped_all) {
                        res.sei_filler_saved_bytes += unit_total;
                        continue;
                    }
                    res.sei_filler_saved_bytes += (n.len - cleaned_sei.size());
                    detail::append_be_n(out, static_cast<uint32_t>(cleaned_sei.size()), nal_length_size);
                    out.insert(out.end(), cleaned_sei.begin(), cleaned_sei.end());
                    continue;
                }
            }
            detail::append_be_n(out, static_cast<uint32_t>(n.len), nal_length_size);
            out.insert(out.end(), n.ptr, n.ptr + n.len);
        }

        // never produce an empty 0-byte sample
        if (out.empty() || out.size() >= size) {
            res.filler_saved_bytes = 0;
            res.sei_filler_saved_bytes = 0;
            res.aud_saved_bytes = 0;
            res.dup_param_saved_bytes = 0;
            res.data.assign(sample, sample + size);
            return res;
        }
        res.shrunk = true;
        res.data = std::move(out);
        return res;
    }

    if (codec == VideoCodec::av1) {
        std::vector<detail::ParsedObu> obus;
        if (!detail::parse_av1_sample_obus(sample, size, obus)) {
            res.data.assign(sample, sample + size);
            return res;
        }
        res.parsed = true;

        std::vector<uint8_t> out;
        out.reserve(size);

        for (const auto& o : obus) {
            if (cfg.strip_filler && o.type == 15u &&
                detail::is_valid_av1_padding_payload(o.payload, o.payload_size)) {
                res.filler_saved_bytes += o.total_size;
                continue;
            }
            if (cfg.strip_av1_td && o.type == 2u && o.payload_size == 0u) {
                res.av1_td_saved_bytes += o.total_size;
                continue;
            }
            if (o.has_size && cfg.minimize_av1_leb128) {
                const std::size_t min_lb = detail::minimal_leb128_size(o.payload_size);
                if (min_lb < o.leb_bytes) {
                    res.av1_leb128_saved_bytes += (o.leb_bytes - min_lb);
                    out.push_back(o.header);
                    if (o.has_ext) out.push_back(o.ext);
                    detail::append_minimal_leb128(out, o.payload_size);
                    out.insert(out.end(), o.payload, o.payload + o.payload_size);
                    continue;
                }
            }
            out.insert(out.end(), sample + o.start, sample + o.start + o.total_size);
        }

        if (out.empty() || out.size() >= size) {
            res.filler_saved_bytes = 0;
            res.av1_td_saved_bytes = 0;
            res.av1_leb128_saved_bytes = 0;
            res.data.assign(sample, sample + size);
            return res;
        }
        res.shrunk = true;
        res.data = std::move(out);
        return res;
    }

    res.data.assign(sample, sample + size);
    return res;
}

bool verify_sample_equal(const uint8_t* a,
                         std::size_t a_size,
                         const uint8_t* b,
                         std::size_t b_size,
                         VideoCodec codec,
                         uint8_t nal_length_size,
                         const std::vector<std::vector<uint8_t>>& config_param_sets,
                         bool allow_dup_param_strip,
                         bool allow_aud_strip,
                         bool allow_td_strip) {
    if (a_size == b_size && (a_size == 0u || std::memcmp(a, b, a_size) == 0)) return true;
    if (!a || !b || a_size == 0u || b_size == 0u) return false;

    if (codec == VideoCodec::h264 || codec == VideoCodec::hevc) {
        const bool is_hevc = (codec == VideoCodec::hevc);
        std::vector<detail::ParsedNal> na, nb;
        if (!detail::parse_length_prefixed_nals(a, a_size, codec, nal_length_size, na) ||
            !detail::parse_length_prefixed_nals(b, b_size, codec, nal_length_size, nb)) {
            return false;
        }

        auto filter_nals = [&](const std::vector<detail::ParsedNal>& src) {
            std::vector<detail::ParsedNal> kept;
            kept.reserve(src.size());
            bool modified_ps = false;
            for (const auto& n : src) {
                if (detail::is_valid_filler_nal(n.ptr, n.len, is_hevc)) continue;
                if (allow_aud_strip && detail::is_aud_nal(codec, n.type)) continue;
                if (detail::is_param_set_nal(codec, n.type)) {
                    const bool in_cfg = (n.layer_id == 0u) &&
                                        detail::matches_config_set(n.ptr, n.len, config_param_sets);
                    if (!in_cfg) {
                        modified_ps = true;
                    } else if (allow_dup_param_strip && !modified_ps) {
                        continue;
                    }
                }
                if (detail::is_sei_nal(codec, n.type) &&
                    detail::is_pure_filler_sei_nal(n.ptr, n.len, is_hevc)) {
                    continue;
                }
                kept.push_back(n);
            }
            return kept;
        };

        const auto ka = filter_nals(na);
        const auto kb = filter_nals(nb);
        if (ka.size() != kb.size()) return false;
        for (std::size_t i = 0; i < ka.size(); ++i) {
            if (ka[i].type != kb[i].type) return false;
            if (detail::is_sei_nal(codec, ka[i].type)) {
                if (!detail::verify_sei_nals_equal(ka[i].ptr, ka[i].len, kb[i].ptr, kb[i].len, is_hevc)) {
                    return false;
                }
            } else {
                if (ka[i].len != kb[i].len || std::memcmp(ka[i].ptr, kb[i].ptr, ka[i].len) != 0) {
                    return false;
                }
            }
        }
        return true;
    }

    if (codec == VideoCodec::av1) {
        std::vector<detail::ParsedObu> oa, ob;
        if (!detail::parse_av1_sample_obus(a, a_size, oa) ||
            !detail::parse_av1_sample_obus(b, b_size, ob)) {
            return false;
        }
        // every non-last obu in b must have obu_has_size_field set
        for (std::size_t i = 0; i + 1u < ob.size(); ++i) {
            if (!ob[i].has_size) return false;
        }

        auto filter_obus = [&](const std::vector<detail::ParsedObu>& src) {
            std::vector<detail::ParsedObu> kept;
            kept.reserve(src.size());
            for (const auto& o : src) {
                if (o.type == 15u && detail::is_valid_av1_padding_payload(o.payload, o.payload_size)) continue;
                if (allow_td_strip && o.type == 2u && o.payload_size == 0u) continue;
                kept.push_back(o);
            }
            return kept;
        };

        const auto ka = filter_obus(oa);
        const auto kb = filter_obus(ob);
        if (ka.size() != kb.size()) return false;
        for (std::size_t i = 0; i < ka.size(); ++i) {
            // header bits except has_size (bit 1) must match identically
            if ((ka[i].header & 0xFDu) != (kb[i].header & 0xFDu)) return false;
            if (ka[i].has_ext != kb[i].has_ext) return false;
            if (ka[i].has_ext && ka[i].ext != kb[i].ext) return false;
            if (ka[i].payload_size != kb[i].payload_size) return false;
            if (ka[i].payload_size > 0u &&
                std::memcmp(ka[i].payload, kb[i].payload, ka[i].payload_size) != 0) {
                return false;
            }
        }
        return true;
    }

    return false;
}

} // namespace vidclean
