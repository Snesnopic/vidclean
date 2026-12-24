#include "isobmff.hpp"
#include "codec_clean.hpp"
#include "io_util.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace vidclean::detail {

namespace {

constexpr int kMaxBoxDepth = 16;
constexpr uint64_t kMaxMoovBytes = 256ULL * 1024ULL * 1024ULL;
constexpr uint64_t kMaxMoofBytes = 64ULL * 1024ULL * 1024ULL;
constexpr uint32_t kMaxSamplesPerTrack = 50000000u;
constexpr uint32_t kMaxCleanSampleBytes = 64u * 1024u * 1024u;
constexpr std::size_t kStreamBufBytes = 1024u * 1024u;
constexpr std::size_t kBatchMaxSamples = 256u;
constexpr std::size_t kBatchMaxBytes = 32u * 1024u * 1024u;

struct Box {
    char fourcc[4]{};
    uint64_t start = 0;
    uint64_t header_size = 0;
    uint64_t total_size = 0;
    bool explicit_size = true;

    bool is(const char (&tag)[5]) const {
        return std::memcmp(fourcc, tag, 4) == 0;
    }
    uint64_t payload_start() const { return start + header_size; }
    uint64_t payload_size() const { return total_size > header_size ? total_size - header_size : 0; }
    uint64_t end() const { return start + total_size; }
};

bool is_padding_box(const Box& b) {
    return b.is("free") || b.is("skip") || b.is("wide");
}

bool is_gps_index_box(const Box& b) {
    return b.is("gps ") || b.is("gps0");
}

constexpr uint8_t kC2paUuid[16] = {
    0xD8u, 0xFEu, 0xC3u, 0xD6u, 0x1Bu, 0x0Eu, 0x48u, 0x3Cu,
    0x92u, 0x97u, 0x58u, 0x28u, 0x87u, 0x7Eu, 0xC4u, 0x81u
};

bool is_drm_box(const Box& b) {
    return b.is("pssh") || b.is("senc") || b.is("saio") || b.is("saiz") ||
           b.is("sinf") || b.is("schm") || b.is("tenc") || b.is("encv") ||
           b.is("enca") || b.is("encu") || b.is("enct");
}

bool is_valid_leading_box(const Box& b) {
    return b.is("ftyp") || b.is("moov") || b.is("mdat") || b.is("wide") || b.is("free");
}

bool is_printable_fourcc(const char f[4]) {
    for (int i = 0; i < 4; ++i) {
        const unsigned char c = static_cast<unsigned char>(f[i]);
        if (c < 0x20u || c > 0x7Eu) return false;
    }
    return true;
}

bool is_all_zero_mem(const uint8_t* p, uint64_t len) {
    for (uint64_t i = 0; i < len; ++i) {
        if (p[i] != 0u) return false;
    }
    return true;
}

bool is_all_zero_stream(std::ifstream& in, uint64_t start, uint64_t len) {
    if (len == 0u) return true;
    in.seekg(static_cast<std::streamoff>(start));
    std::array<uint8_t, 65536> buf{};
    uint64_t left = len;
    while (left > 0u) {
        const std::size_t n = static_cast<std::size_t>(std::min<uint64_t>(left, buf.size()));
        in.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(n));
        if (!in) return false;
        for (std::size_t i = 0; i < n; ++i) {
            if (buf[i] != 0u) return false;
        }
        left -= n;
    }
    return true;
}

bool is_removable_padding_mem(const uint8_t* base, uint64_t base_off, const Box& b) {
    return is_padding_box(b) && is_all_zero_mem(base + (b.payload_start() - base_off), b.payload_size());
}

bool is_removable_padding_stream(std::ifstream& in, const Box& b) {
    return is_padding_box(b) && is_all_zero_stream(in, b.payload_start(), b.payload_size());
}

bool is_c2pa_uuid_mem(const uint8_t* base, uint64_t base_off, const Box& b) {
    if (!b.is("uuid") || b.payload_size() < 16u) return false;
    return std::memcmp(base + (b.payload_start() - base_off), kC2paUuid, 16u) == 0;
}

bool is_c2pa_uuid_stream(std::ifstream& in, const Box& b) {
    if (!b.is("uuid") || b.payload_size() < 16u) return false;
    uint8_t u[16]{};
    in.seekg(static_cast<std::streamoff>(b.payload_start()));
    in.read(reinterpret_cast<char*>(u), 16);
    return static_cast<bool>(in) && std::memcmp(u, kC2paUuid, 16u) == 0;
}

// exact ceil((a * b) / d) without 64-bit overflow (returns false on overflow)
bool mul_div_ceil_u64(uint64_t a, uint64_t b, uint64_t d, uint64_t& out) {
    if (d == 0u) return false;
    if (a == 0u || b == 0u) {
        out = 0;
        return true;
    }
    // compute 128-bit product a * b = (hi << 64) | lo
    const uint64_t a_lo = a & 0xFFFFFFFFULL;
    const uint64_t a_hi = a >> 32u;
    const uint64_t b_lo = b & 0xFFFFFFFFULL;
    const uint64_t b_hi = b >> 32u;

    const uint64_t p0 = a_lo * b_lo;
    const uint64_t p1 = a_lo * b_hi;
    const uint64_t p2 = a_hi * b_lo;
    const uint64_t p3 = a_hi * b_hi;

    const uint64_t mid = (p0 >> 32u) + (p1 & 0xFFFFFFFFULL) + (p2 & 0xFFFFFFFFULL);
    uint64_t lo = (p0 & 0xFFFFFFFFULL) | (mid << 32u);
    uint64_t hi = p3 + (p1 >> 32u) + (p2 >> 32u) + (mid >> 32u);

    // add (d - 1) for ceiling
    const uint64_t add = d - 1u;
    if (lo > std::numeric_limits<uint64_t>::max() - add) {
        if (hi == std::numeric_limits<uint64_t>::max()) return false;
        ++hi;
    }
    lo += add;

    if (hi >= d) return false; // quotient exceeds uint64_t
    if (hi == 0u) {
        out = lo / d;
        return true;
    }

    // binary long division of (hi:lo) / d
    uint64_t q = 0;
    uint64_t rem = hi;
    for (int i = 63; i >= 0; --i) {
        const uint64_t bit = (lo >> static_cast<unsigned>(i)) & 1u;
        const bool carry = (rem >> 63u) != 0u;
        rem = (rem << 1u) | bit;
        if (carry || rem >= d) {
            rem -= d;
            q |= (1ULL << static_cast<unsigned>(i));
        }
    }
    out = q;
    return true;
}

bool parse_boxes_stream(std::ifstream& in, uint64_t range_start, uint64_t range_end,
                        std::vector<Box>& out, std::string& err) {
    out.clear();
    uint64_t pos = range_start;
    while (pos + 8u <= range_end) {
        uint8_t hdr[16];
        in.seekg(static_cast<std::streamoff>(pos));
        in.read(reinterpret_cast<char*>(hdr), 8);
        if (!in) { err = "truncated box header"; return false; }

        Box box;
        box.start = pos;
        const uint32_t size32 = read_be32(hdr);
        std::memcpy(box.fourcc, hdr + 4, 4);

        if (size32 == 1u) {
            if (pos + 16u > range_end) { err = "truncated largesize box header"; return false; }
            in.read(reinterpret_cast<char*>(hdr + 8), 8);
            if (!in) { err = "truncated largesize box header"; return false; }
            box.header_size = 16;
            box.total_size = read_be64(hdr + 8);
        } else if (size32 == 0u) {
            box.header_size = 8;
            box.total_size = range_end - pos;
            box.explicit_size = false;
        } else {
            box.header_size = 8;
            box.total_size = size32;
        }

        if (box.total_size < box.header_size || box.total_size > range_end - pos) {
            err = "box size out of range";
            return false;
        }
        out.push_back(box);
        pos += box.total_size;
        if (!box.explicit_size) break;
    }
    return pos == range_end;
}

bool parse_boxes_mem(const uint8_t* base, uint64_t base_file_off,
                     uint64_t range_start, uint64_t range_end,
                     std::vector<Box>& out) {
    out.clear();
    uint64_t pos = range_start;
    while (pos + 8u <= range_end) {
        const uint8_t* p = base + (pos - base_file_off);
        Box box;
        box.start = pos;
        const uint32_t size32 = read_be32(p);
        std::memcpy(box.fourcc, p + 4, 4);
        if (size32 == 1u) {
            if (pos + 16u > range_end) return false;
            box.header_size = 16;
            box.total_size = read_be64(p + 8);
        } else if (size32 == 0u) {
            box.header_size = 8;
            box.total_size = range_end - pos;
            box.explicit_size = false;
        } else {
            box.header_size = 8;
            box.total_size = size32;
        }
        if (box.total_size < box.header_size || box.total_size > range_end - pos) return false;
        out.push_back(box);
        pos += box.total_size;
        if (!box.explicit_size) break;
    }
    return pos == range_end;
}

bool parse_boxes_mem_allow_qt_zero_term(const uint8_t* base, uint64_t base_file_off,
                                        uint64_t range_start, uint64_t range_end,
                                        std::vector<Box>& out) {
    if (parse_boxes_mem(base, base_file_off, range_start, range_end, out)) return true;
    if (range_end >= range_start + 4u) {
        const uint8_t* tail = base + (range_end - 4u - base_file_off);
        if (read_be32(tail) == 0u) {
            return parse_boxes_mem(base, base_file_off, range_start, range_end - 4u, out);
        }
    }
    return false;
}

// returns true if an unreferenced mdat gap is all zeros or macos crash-safe stale moov/moof + zeros
bool is_removable_mdat_gap(std::ifstream& in, uint64_t start, uint64_t end) {
    if (start >= end) return true;
    if (is_all_zero_stream(in, start, end - start)) return true;

    uint64_t pos = start;
    bool saw_stale_hdr = false;
    while (pos < end) {
        if (saw_stale_hdr && is_all_zero_stream(in, pos, end - pos)) return true;
        if (end - pos < 8u) return false;
        uint8_t hdr[16]{};
        in.seekg(static_cast<std::streamoff>(pos));
        in.read(reinterpret_cast<char*>(hdr), 8);
        if (!in) return false;

        Box box;
        box.start = pos;
        const uint32_t size32 = read_be32(hdr);
        std::memcpy(box.fourcc, hdr + 4, 4);
        if (size32 == 1u) {
            if (end - pos < 16u) return false;
            in.read(reinterpret_cast<char*>(hdr + 8), 8);
            if (!in) return false;
            box.header_size = 16;
            box.total_size = read_be64(hdr + 8);
        } else if (size32 == 0u) {
            return false;
        } else {
            box.header_size = 8;
            box.total_size = size32;
        }
        if (box.total_size < box.header_size || box.total_size > end - pos) return false;

        if (box.is("moov") || box.is("moof")) {
            const uint64_t cap = box.is("moov") ? kMaxMoovBytes : kMaxMoofBytes;
            if (box.total_size > cap) return false;
            std::vector<Box> ch;
            std::string perr;
            if (!parse_boxes_stream(in, box.payload_start(), box.end(), ch, perr) || ch.empty()) {
                return false;
            }
            bool has_required = false;
            for (const auto& c : ch) {
                if (!is_printable_fourcc(c.fourcc)) return false;
                if (box.is("moov") && c.is("mvhd") && c.payload_size() >= 96u) {
                    uint8_t ver = 0;
                    in.seekg(static_cast<std::streamoff>(c.payload_start()));
                    in.read(reinterpret_cast<char*>(&ver), 1);
                    if (in && (ver == 0u || (ver == 1u && c.payload_size() >= 108u))) {
                        has_required = true;
                    }
                } else if (box.is("moof") && c.is("mfhd") && c.payload_size() == 8u) {
                    has_required = true;
                }
            }
            if (!has_required) return false;
            saw_stale_hdr = true;
        } else if (saw_stale_hdr && is_removable_padding_stream(in, box)) {
            // allow all-zero padding boxes after a stale crash-safe header
        } else {
            return false;
        }
        pos += box.total_size;
    }
    return saw_stale_hdr && pos == end;
}

std::vector<uint8_t> wrap_box(const char (&tag)[5], const std::vector<uint8_t>& payload) {
    std::vector<uint8_t> out;
    const uint64_t total8 = 8ULL + payload.size();
    if (total8 <= std::numeric_limits<uint32_t>::max()) {
        out.reserve(static_cast<std::size_t>(total8));
        append_be32(out, static_cast<uint32_t>(total8));
        out.insert(out.end(), tag, tag + 4);
    } else {
        const uint64_t total16 = 16ULL + payload.size();
        out.reserve(static_cast<std::size_t>(total16));
        append_be32(out, 1u);
        out.insert(out.end(), tag, tag + 4);
        append_be64(out, total16);
    }
    out.insert(out.end(), payload.begin(), payload.end());
    return out;
}

struct SpecialBoxFlags {
    bool has_iloc = false;
    bool has_drm = false;
    bool has_c2pa = false;
    bool has_gps = false;
};

void scan_meta_special_mem(const uint8_t* base, uint64_t base_off, const Box& meta,
                           int depth, SpecialBoxFlags& out);

void scan_special_boxes_mem(const uint8_t* base, uint64_t base_off, const Box& parent,
                            int depth, SpecialBoxFlags& out) {
    if (depth > kMaxBoxDepth) return;
    std::vector<Box> children;
    // inspect all parsed boxes even if a trailing quicktime zero terminator stops parse_boxes_mem
    (void)parse_boxes_mem(base, base_off, parent.payload_start(), parent.end(), children);
    for (const auto& c : children) {
        if (c.is("iloc")) out.has_iloc = true;
        if (is_drm_box(c)) out.has_drm = true;
        if (is_gps_index_box(c)) out.has_gps = true;
        if (is_c2pa_uuid_mem(base, base_off, c)) out.has_c2pa = true;

        if (c.is("meta")) {
            scan_meta_special_mem(base, base_off, c, depth + 1, out);
        } else if (c.is("trak") || c.is("mdia") || c.is("minf") || c.is("stbl") ||
                   c.is("udta") || c.is("moof") || c.is("traf") || c.is("mvex")) {
            scan_special_boxes_mem(base, base_off, c, depth + 1, out);
        }
    }
}

void scan_meta_special_mem(const uint8_t* base, uint64_t base_off, const Box& meta,
                           int depth, SpecialBoxFlags& out) {
    if (depth > kMaxBoxDepth) return;
    auto inspect_children = [&](const std::vector<Box>& ch) {
        for (const auto& c : ch) {
            if (c.is("iloc")) out.has_iloc = true;
            if (is_drm_box(c)) out.has_drm = true;
            if (is_gps_index_box(c)) out.has_gps = true;
            if (is_c2pa_uuid_mem(base, base_off, c)) out.has_c2pa = true;
            if (c.is("meta")) scan_meta_special_mem(base, base_off, c, depth + 1, out);
            else if (c.is("udta")) scan_special_boxes_mem(base, base_off, c, depth + 1, out);
        }
    };
    std::vector<Box> ch;
    if (meta.payload_size() >= 12u) {
        const bool ok4 = parse_boxes_mem(base, base_off, meta.payload_start() + 4u, meta.end(), ch);
        inspect_children(ch);
        if (ok4) return;
    }
    (void)parse_boxes_mem(base, base_off, meta.payload_start(), meta.end(), ch);
    inspect_children(ch);
}

void scan_top_box_special_stream(std::ifstream& in, const Box& b, int depth, SpecialBoxFlags& out) {
    if (depth > kMaxBoxDepth) return;
    if (b.is("iloc")) out.has_iloc = true;
    if (is_drm_box(b)) out.has_drm = true;
    if (is_gps_index_box(b)) out.has_gps = true;
    if (is_c2pa_uuid_stream(in, b)) out.has_c2pa = true;

    std::vector<Box> ch;
    std::string err;
    if (b.is("meta")) {
        if (b.payload_size() >= 12u) {
            const bool ok4 = parse_boxes_stream(in, b.payload_start() + 4u, b.end(), ch, err);
            for (const auto& c : ch) scan_top_box_special_stream(in, c, depth + 1, out);
            if (ok4) return;
        }
        (void)parse_boxes_stream(in, b.payload_start(), b.end(), ch, err);
        for (const auto& c : ch) scan_top_box_special_stream(in, c, depth + 1, out);
        return;
    }
    if (b.is("udta")) {
        (void)parse_boxes_stream(in, b.payload_start(), b.end(), ch, err);
        for (const auto& c : ch) scan_top_box_special_stream(in, c, depth + 1, out);
    }
}

// scans raw non-mdat bytes for unpatched offset tables or fixed-offset boxes regardless of box nesting
const char* find_unknown_offsets_mem(const uint8_t* data, std::size_t size,
                                     uint64_t origin, uint64_t region_end,
                                     const std::vector<uint64_t>& known_tables) {
    for (std::size_t i = 4u; i + 4u <= size; ++i) {
        const uint8_t* t = data + i;
        if (*t != 's' && *t != 'c' && *t != 'i' && *t != 'g' && *t != 't' && *t != 'r' && *t != 'u') {
            continue;
        }
        const auto is = [t](const char (&tag)[5]) { return std::memcmp(t, tag, 4) == 0; };
        const uint64_t left = region_end - (origin + i);
        const bool co64 = is("co64");
        if (co64 || is("stco")) {
            const uint32_t box_sz = read_be32(t - 4);
            const std::size_t cnt_off = (box_sz == 1u) ? 16u : 8u;
            const std::size_t entries_off = cnt_off + 4u;
            if (i + entries_off > size || left < entries_off) continue;
            const uint64_t count = read_be32(t + cnt_off);
            const uint64_t width = co64 ? 8u : 4u;
            if (count == 0u || count > (left - entries_off) / width) continue;
            if (!std::binary_search(known_tables.begin(), known_tables.end(), origin + i)) {
                return "chunk offset table outside sample table";
            }
        } else if (is("iloc") || is("saio") || is("gps ") || is("gps0") ||
                   is("cmov") || is("rmra") || is("tfra")) {
            const uint32_t len = read_be32(t - 4);
            if (len > 1u && (len < 8u || static_cast<uint64_t>(len) - 4u > left)) continue;
            if (is("iloc")) return "iloc item offsets";
            if (is("saio")) return "saio auxiliary offsets";
            if (is("gps ") || is("gps0")) return "camera GPS absolute-offset index box";
            if (is("cmov") || is("rmra")) return "QuickTime compressed/reference moov";
            return "tfra fragment offset index";
        } else if (is("uuid")) {
            const uint32_t len = read_be32(t - 4);
            if (len > 1u && (len < 24u || static_cast<uint64_t>(len) - 4u > left)) continue;
            const std::size_t uuid_off = (len == 1u) ? 12u : 4u;
            if (i + uuid_off + 16u <= size && left >= uuid_off + 16u &&
                std::memcmp(t + uuid_off, kC2paUuid, 16u) == 0) {
                return "C2PA content credentials manifest";
            }
        }
    }
    return nullptr;
}

const char* find_unknown_offsets_stream(std::ifstream& in, const Box& b, bool& read_ok) {
    constexpr std::size_t kOverlap = 32u;
    read_ok = true;
    if (b.total_size < 8u) return nullptr;
    std::vector<uint8_t> buf;
    uint64_t pos = b.start;
    while (pos < b.end()) {
        const std::size_t chunk = static_cast<std::size_t>(std::min<uint64_t>(b.end() - pos, kStreamBufBytes));
        buf.resize(chunk);
        in.seekg(static_cast<std::streamoff>(pos));
        in.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(chunk));
        if (!in) {
            read_ok = false;
            return nullptr;
        }
        if (const char* why = find_unknown_offsets_mem(buf.data(), buf.size(), pos, b.end(), {})) {
            return why;
        }
        if (pos + chunk >= b.end()) return nullptr;
        pos += chunk - kOverlap;
    }
    return nullptr;
}

bool probe_stsd_video(const uint8_t* stsd_payload, std::size_t stsd_size,
                      bool is_video_handler, CodecConfigInfo& out_cfg, bool& out_encrypted) {
    out_cfg = {};
    out_encrypted = false;
    if (stsd_size < 16u) return false;
    const uint32_t entry_count = read_be32(stsd_payload + 4);
    if (entry_count == 0u) return false;

    std::vector<Box> entries;
    if (!parse_boxes_mem_allow_qt_zero_term(stsd_payload, 0, 8u, stsd_size, entries) ||
        entries.size() != entry_count) {
        return false;
    }

    for (const auto& e : entries) {
        if (is_drm_box(e)) {
            out_encrypted = true;
            return false;
        }
        // scan child boxes of visual/audio entries for sinf/schm/tenc encryption boxes
        if (e.payload_size() >= 78u) {
            std::vector<Box> vch;
            if (parse_boxes_mem_allow_qt_zero_term(stsd_payload, 0, e.payload_start() + 78u, e.end(), vch)) {
                for (const auto& c : vch) {
                    if (is_drm_box(c)) {
                        out_encrypted = true;
                        return false;
                    }
                }
            }
        }
        if (e.payload_size() >= 28u) {
            const uint16_t sver = read_be16(stsd_payload + e.payload_start() + 8u);
            const uint64_t shdr = (sver == 0u) ? 28u : (sver == 1u) ? 44u : (sver == 2u) ? 64u : 0u;
            if (shdr > 0u && e.payload_size() > shdr) {
                std::vector<Box> sch;
                if (parse_boxes_mem_allow_qt_zero_term(stsd_payload, 0, e.payload_start() + shdr, e.end(), sch)) {
                    for (const auto& c : sch) {
                        if (is_drm_box(c)) {
                            out_encrypted = true;
                            return false;
                        }
                    }
                }
            }
        }
    }

    if (!is_video_handler || entry_count != 1u) return false;
    const Box& e = entries[0];
    if (e.payload_size() < 78u) return false;

    const bool is_avc1 = e.is("avc1") || e.is("avc2");
    const bool is_avc3 = e.is("avc3") || e.is("avc4");
    const bool is_hvc1 = e.is("hvc1");
    const bool is_hev1 = e.is("hev1");
    const bool is_av01 = e.is("av01");
    if (!is_avc1 && !is_avc3 && !is_hvc1 && !is_hev1 && !is_av01) return false;

    std::vector<Box> children;
    if (!parse_boxes_mem_allow_qt_zero_term(stsd_payload, 0, e.payload_start() + 78u, e.end(), children)) {
        return false;
    }

    for (const auto& c : children) {
        if ((is_avc1 || is_avc3) && c.is("avcC")) {
            return parse_avcc(stsd_payload + c.payload_start(),
                              static_cast<std::size_t>(c.payload_size()), is_avc1, out_cfg);
        }
        if ((is_hvc1 || is_hev1) && c.is("hvcC")) {
            return parse_hvcc(stsd_payload + c.payload_start(),
                              static_cast<std::size_t>(c.payload_size()), is_hvc1, out_cfg);
        }
        if (is_av01 && c.is("av1C")) {
            return parse_av1c(stsd_payload + c.payload_start(),
                              static_cast<std::size_t>(c.payload_size()), out_cfg);
        }
    }
    return false;
}

// returns true only when stsz.const_sample_size unambiguously matches sound stsd frame size
bool verify_sound_const_sample_size(const uint8_t* stsd_payload, std::size_t stsd_size,
                                    uint32_t const_sz) {
    if (stsd_size < 16u || const_sz == 0u) return false;
    const uint32_t entry_count = read_be32(stsd_payload + 4);
    if (entry_count != 1u) return false;

    std::vector<Box> entries;
    if (!parse_boxes_mem_allow_qt_zero_term(stsd_payload, 0, 8u, stsd_size, entries) ||
        entries.size() != 1u) {
        return false;
    }
    const Box& e = entries[0];
    if (e.payload_size() < 28u) return false;
    const uint8_t* ep = stsd_payload + e.payload_start();
    const uint16_t ver = read_be16(ep + 8u);

    auto pcm_bytes_per_ch = [&](uint16_t bits) -> uint32_t {
        if (e.is("raw ") || e.is("NONE") || e.is("ulaw") || e.is("alaw")) {
            return (bits == 0u || bits == 8u) ? 1u : 0u;
        }
        if (e.is("twos") || e.is("sowt")) {
            if (bits == 8u || bits == 16u || bits == 24u || bits == 32u) return bits / 8u;
            return 0u;
        }
        if (e.is("in24")) return 3u;
        if (e.is("in32") || e.is("fl32")) return 4u;
        if (e.is("fl64")) return 8u;
        return 0u;
    };

    if (ver == 0u) {
        const uint16_t ch = read_be16(ep + 16u);
        const uint16_t bits = read_be16(ep + 18u);
        const uint32_t bpc = pcm_bytes_per_ch(bits);
        return ch > 0u && bpc > 0u && static_cast<uint64_t>(ch) * bpc == const_sz;
    }
    if (ver == 1u) {
        if (e.payload_size() < 44u) return false;
        const uint16_t ch = read_be16(ep + 16u);
        const uint16_t bits = read_be16(ep + 18u);
        const uint32_t spp = read_be32(ep + 28u);
        const uint32_t bpf = read_be32(ep + 36u);
        if (spp != 1u || bpf == 0u || bpf != const_sz) return false;
        const uint32_t bpc = pcm_bytes_per_ch(bits);
        if (bpc > 0u && (ch == 0u || static_cast<uint64_t>(ch) * bpc != const_sz)) return false;
        return true;
    }
    if (ver == 2u) {
        if (e.payload_size() < 56u) return false;
        const uint32_t bpp = read_be32(ep + 48u);
        const uint32_t fpp = read_be32(ep + 52u);
        return fpp == 1u && bpp > 0u && bpp == const_sz;
    }
    return false;
}

struct StscEntry {
    uint32_t first_chunk = 0; // 1-based
    uint32_t samples_per_chunk = 0;
    uint32_t sample_desc_idx = 1;
};

struct ElstEntry {
    uint64_t segment_duration = 0;
    int64_t media_time = 0;
    uint32_t media_rate = 0x00010000u;
};

struct TrackInfo {
    uint64_t mdhd_duration = 0;
    uint64_t tkhd_duration = 0;
    uint64_t stsz_entries_rel = 0;
    uint64_t stco_entries_rel = 0;
    uint64_t stco_type_pos = 0;
    std::vector<ElstEntry> elst;
    std::vector<uint32_t> sample_sizes;
    std::vector<uint64_t> chunk_offsets;
    std::vector<StscEntry> stsc;
    std::vector<std::pair<uint32_t, uint32_t>> stts; // (count, delta)
    std::vector<std::pair<uint32_t, int64_t>> ctts;  // (count, offset)
    std::vector<uint32_t> stss;                      // 1-based sync sample numbers
    std::vector<uint8_t> sdtp;
    CodecConfigInfo codec_cfg;
    Box trak_box;
    uint32_t track_id = 0;
    uint32_t media_timescale = 0;
    uint32_t const_sample_size = 0;
    uint32_t sample_count = 0;
    char handler[4]{};
    bool is_video = false;
    bool is_sound = false;
    bool sound_const_size_untrusted = false;
    bool is_hint = false;
    bool has_stz2 = false;
    bool has_subs = false;
    bool has_saio = false;
    bool has_sdtp = false;
    bool has_unsupported_sbgp = false;
    bool has_roll_sbgp = false;
    bool has_roll_sgpd = false;
    uint32_t roll_sbgp_sample_count = 0;
    uint32_t roll_sbgp_group_idx = 0;
    bool external_dref = false;
    bool encrypted = false;
    bool has_elst = false;
    bool cleanable_video = false;
    bool co64 = false;
    bool has_ctts = false;
    uint8_t ctts_version = 0;
    bool has_stss = false;
};

struct ChunkRef {
    std::size_t track_idx = 0;
    std::size_t chunk_idx = 0;
    std::size_t mdat_idx = 0;
    uint64_t orig_offset = 0;
    uint64_t orig_size = 0;
    uint32_t first_sample = 0;
    uint32_t sample_count = 0;
    uint32_t sample_desc_idx = 1;
    uint64_t new_offset = 0;
    uint64_t new_size = 0;
};

struct MoovStripPlan {
    std::vector<std::pair<uint64_t, uint64_t>> removed;
    std::vector<uint64_t> prefix_len;
    std::map<uint64_t, uint64_t> dec_by_rel;
    std::map<uint64_t, Box> box_by_rel;

    void finalize() {
        std::sort(removed.begin(), removed.end());
        prefix_len.resize(removed.size() + 1u);
        prefix_len[0] = 0;
        for (std::size_t i = 0; i < removed.size(); ++i) {
            prefix_len[i + 1u] = prefix_len[i] + removed[i].second;
        }
    }

    [[nodiscard]] uint64_t shift(uint64_t rel_pos) const {
        if (removed.empty()) return rel_pos;
        const auto it = std::lower_bound(
            removed.begin(), removed.end(), rel_pos,
            [](const std::pair<uint64_t, uint64_t>& entry, uint64_t pos) { return entry.first < pos; });
        const std::size_t idx = static_cast<std::size_t>(it - removed.begin());
        return rel_pos - prefix_len[idx];
    }
};

void collect_moov_padding(const uint8_t* moov_data, uint64_t moov_start,
                          const Box& parent, uint64_t child_start,
                          std::vector<Box>& ancestors, MoovStripPlan& plan, int depth) {
    if (depth > kMaxBoxDepth) return;
    std::vector<Box> children;
    if (!parse_boxes_mem(moov_data, moov_start, child_start, parent.end(), children)) return;

    for (const auto& c : children) {
        if (is_removable_padding_mem(moov_data, moov_start, c)) {
            plan.removed.emplace_back(c.start - moov_start, c.total_size);
            for (const auto& anc : ancestors) {
                const uint64_t rel = anc.start - moov_start;
                plan.dec_by_rel[rel] += c.total_size;
                plan.box_by_rel.emplace(rel, anc);
            }
        } else if (c.is("trak") || c.is("mdia") || c.is("minf") || c.is("udta")) {
            ancestors.push_back(c);
            collect_moov_padding(moov_data, moov_start, c, c.payload_start(), ancestors, plan, depth + 1);
            ancestors.pop_back();
        } else if (c.is("meta") && c.payload_size() >= 12u) {
            const uint8_t* mp = moov_data + (c.payload_start() - moov_start);
            std::vector<Box> probe;
            if (read_be32(mp) == 0u &&
                parse_boxes_mem(moov_data, moov_start, c.payload_start() + 4u, c.end(), probe)) {
                ancestors.push_back(c);
                collect_moov_padding(moov_data, moov_start, c, c.payload_start() + 4u, ancestors, plan, depth + 1);
                ancestors.pop_back();
            } else if (parse_boxes_mem(moov_data, moov_start, c.payload_start(), c.end(), probe)) {
                ancestors.push_back(c);
                collect_moov_padding(moov_data, moov_start, c, c.payload_start(), ancestors, plan, depth + 1);
                ancestors.pop_back();
            }
        }
    }
}

bool parse_mvhd_info(const uint8_t* moov_data, uint64_t moov_start, const Box& mvhd,
                     uint32_t& timescale_out, uint64_t& duration_out) {
    const uint8_t* p = moov_data + (mvhd.payload_start() - moov_start);
    const uint64_t plen = mvhd.payload_size();
    if (plen < 24u) return false;
    const uint8_t v = p[0];
    if (v == 0u) {
        if (plen < 96u) return false;
        timescale_out = read_be32(p + 12);
        duration_out = read_be32(p + 16);
        return timescale_out != 0u;
    }
    if (v == 1u) {
        if (plen < 108u) return false;
        timescale_out = read_be32(p + 20);
        duration_out = read_be64(p + 24);
        return timescale_out != 0u;
    }
    return false;
}

bool parse_track(const uint8_t* moov_data, uint64_t moov_start, const Box& trak,
                 TrackInfo& tr, std::string& err) {
    tr.trak_box = trak;
    std::vector<Box> trak_ch;
    if (!parse_boxes_mem(moov_data, moov_start, trak.payload_start(), trak.end(), trak_ch)) {
        err = "malformed trak";
        return false;
    }

    int seen_stbl = 0;
    for (const auto& tc : trak_ch) {
        if (tc.is("tkhd")) {
            const uint8_t* p = moov_data + (tc.payload_start() - moov_start);
            const uint64_t plen = tc.payload_size();
            if (plen < 36u) { err = "truncated tkhd"; return false; }
            const uint8_t v = p[0];
            if (v == 0u) {
                if (plen < 84u) { err = "truncated tkhd v0"; return false; }
                tr.track_id = read_be32(p + 12);
                tr.tkhd_duration = read_be32(p + 20);
            } else if (v == 1u) {
                if (plen < 96u) { err = "truncated tkhd v1"; return false; }
                tr.track_id = read_be32(p + 20);
                tr.tkhd_duration = read_be64(p + 28);
            } else {
                err = "unsupported tkhd version";
                return false;
            }
            continue;
        }
        if (tc.is("edts")) {
            std::vector<Box> edts_ch;
            if (!parse_boxes_mem(moov_data, moov_start, tc.payload_start(), tc.end(), edts_ch)) {
                err = "malformed edts";
                return false;
            }
            for (const auto& ec : edts_ch) {
                if (!ec.is("elst")) continue;
                const uint8_t* ep = moov_data + (ec.payload_start() - moov_start);
                const uint64_t plen = ec.payload_size();
                if (plen < 8u) { err = "truncated elst"; return false; }
                const uint8_t v = ep[0];
                const uint32_t cnt = read_be32(ep + 4);
                const uint64_t esz = (v == 1u) ? 20u : 12u;
                if (v > 1u || static_cast<uint64_t>(cnt) > (plen - 8u) / esz) {
                    err = "invalid elst";
                    return false;
                }
                tr.has_elst = true;
                tr.elst.resize(cnt);
                for (uint32_t i = 0; i < cnt; ++i) {
                    const uint8_t* q = ep + 8u + static_cast<std::size_t>(i) * static_cast<std::size_t>(esz);
                    if (v == 0u) {
                        tr.elst[i].segment_duration = read_be32(q);
                        tr.elst[i].media_time = static_cast<int32_t>(read_be32(q + 4));
                        tr.elst[i].media_rate = read_be32(q + 8);
                    } else {
                        tr.elst[i].segment_duration = read_be64(q);
                        tr.elst[i].media_time = static_cast<int64_t>(read_be64(q + 8));
                        tr.elst[i].media_rate = read_be32(q + 16);
                    }
                }
            }
            continue;
        }
        if (!tc.is("mdia")) continue;

        std::vector<Box> mdia_ch;
        if (!parse_boxes_mem(moov_data, moov_start, tc.payload_start(), tc.end(), mdia_ch)) {
            err = "malformed mdia";
            return false;
        }

        // first pass: read mdhd and hdlr before stsd
        for (const auto& mc : mdia_ch) {
            if (mc.is("mdhd")) {
                const uint8_t* p = moov_data + (mc.payload_start() - moov_start);
                const uint64_t plen = mc.payload_size();
                if (plen < 24u) { err = "truncated mdhd"; return false; }
                const uint8_t v = p[0];
                if (v == 0u) {
                    tr.media_timescale = read_be32(p + 12);
                    tr.mdhd_duration = read_be32(p + 16);
                } else if (v == 1u) {
                    if (plen < 32u) { err = "truncated mdhd v1"; return false; }
                    tr.media_timescale = read_be32(p + 20);
                    tr.mdhd_duration = read_be64(p + 24);
                } else {
                    err = "unsupported mdhd version";
                    return false;
                }
            } else if (mc.is("hdlr") && mc.payload_size() >= 12u) {
                const uint8_t* hp = moov_data + (mc.payload_start() - moov_start);
                std::memcpy(tr.handler, hp + 8, 4);
                if (std::memcmp(tr.handler, "hint", 4) == 0) tr.is_hint = true;
                if (std::memcmp(tr.handler, "vide", 4) == 0) tr.is_video = true;
                if (std::memcmp(tr.handler, "soun", 4) == 0) tr.is_sound = true;
            }
        }

        for (const auto& mc : mdia_ch) {
            if (!mc.is("minf")) continue;
            std::vector<Box> minf_ch;
            if (!parse_boxes_mem(moov_data, moov_start, mc.payload_start(), mc.end(), minf_ch)) {
                err = "malformed minf";
                return false;
            }
            for (const auto& mnc : minf_ch) {
                if (mnc.is("dinf")) {
                    std::vector<Box> dinf_ch;
                    if (parse_boxes_mem(moov_data, moov_start, mnc.payload_start(), mnc.end(), dinf_ch)) {
                        for (const auto& dc : dinf_ch) {
                            if (dc.is("dref") && dc.payload_size() >= 8u) {
                                const uint8_t* dp = moov_data + (dc.payload_start() - moov_start);
                                const uint32_t cnt = read_be32(dp + 4);
                                std::vector<Box> refs;
                                if (!parse_boxes_mem(moov_data, moov_start, dc.payload_start() + 8u, dc.end(), refs) ||
                                    refs.size() != cnt) {
                                    tr.external_dref = true;
                                } else {
                                    for (const auto& r : refs) {
                                        if (r.payload_size() < 4u) { tr.external_dref = true; break; }
                                        const uint8_t* rp = moov_data + (r.payload_start() - moov_start);
                                        if ((read_be32(rp) & 1u) == 0u) tr.external_dref = true;
                                    }
                                }
                            }
                        }
                    }
                    continue;
                }
                if (!mnc.is("stbl")) continue;
                if (++seen_stbl > 1) { err = "duplicate stbl"; return false; }
                std::vector<Box> stbl_ch;
                if (!parse_boxes_mem(moov_data, moov_start, mnc.payload_start(), mnc.end(), stbl_ch)) {
                    err = "malformed stbl";
                    return false;
                }
                const uint8_t* stsd_ptr = nullptr;
                std::size_t stsd_len = 0;
                int seen_stsz = 0;
                int seen_stsc = 0;
                int seen_stco = 0;
                for (const auto& sc : stbl_ch) {
                    const uint8_t* sp = moov_data + (sc.payload_start() - moov_start);
                    const uint64_t plen = sc.payload_size();
                    if (is_drm_box(sc)) {
                        tr.has_saio = true;
                    } else if (sc.is("stz2")) {
                        tr.has_stz2 = true;
                    } else if (sc.is("subs")) {
                        tr.has_subs = true;
                    } else if (sc.is("sbgp")) {
                        if (!tr.has_roll_sbgp && plen == 20u && sp[0] == 0u &&
                            std::memcmp(sp + 4, "roll", 4) == 0 &&
                            read_be32(sp + 8) == 1u && read_be32(sp + 16) >= 1u) {
                            tr.has_roll_sbgp = true;
                            tr.roll_sbgp_sample_count = read_be32(sp + 12);
                            tr.roll_sbgp_group_idx = read_be32(sp + 16);
                        } else {
                            tr.has_unsupported_sbgp = true;
                        }
                    } else if (sc.is("sgpd")) {
                        if (!tr.has_roll_sgpd && plen >= 8u && std::memcmp(sp + 4, "roll", 4) == 0) {
                            tr.has_roll_sgpd = true;
                        } else {
                            tr.has_unsupported_sbgp = true;
                        }
                    } else if (sc.is("sdtp")) {
                        if (plen < 4u) { err = "truncated sdtp"; return false; }
                        tr.has_sdtp = true;
                        tr.sdtp.assign(sp + 4u, sp + plen);
                    } else if (sc.is("stsd")) {
                        stsd_ptr = sp;
                        stsd_len = static_cast<std::size_t>(plen);
                        CodecConfigInfo cinfo;
                        bool enc = false;
                        if (probe_stsd_video(sp, static_cast<std::size_t>(plen), tr.is_video, cinfo, enc)) {
                            tr.codec_cfg = std::move(cinfo);
                            tr.cleanable_video = true;
                        }
                        if (enc) tr.encrypted = true;
                    } else if (sc.is("stsz")) {
                        if (++seen_stsz > 1) { err = "duplicate stsz"; return false; }
                        if (plen < 12u) { err = "truncated stsz"; return false; }
                        tr.const_sample_size = read_be32(sp + 4);
                        tr.sample_count = read_be32(sp + 8);
                        if (tr.sample_count > kMaxSamplesPerTrack) {
                            err = "excessive sample count";
                            return false;
                        }
                        if (tr.const_sample_size == 0u) {
                            if (static_cast<uint64_t>(tr.sample_count) > (plen - 12u) / 4u) {
                                err = "stsz entry count out of range";
                                return false;
                            }
                            tr.stsz_entries_rel = (sc.payload_start() + 12u) - moov_start;
                            tr.sample_sizes.resize(tr.sample_count);
                            for (uint32_t i = 0; i < tr.sample_count; ++i) {
                                tr.sample_sizes[i] = read_be32(sp + 12u + static_cast<std::size_t>(i) * 4u);
                            }
                        }
                    } else if (sc.is("stsc")) {
                        if (++seen_stsc > 1) { err = "duplicate stsc"; return false; }
                        if (plen < 8u) { err = "truncated stsc"; return false; }
                        const uint32_t cnt = read_be32(sp + 4);
                        if (static_cast<uint64_t>(cnt) > (plen - 8u) / 12u) {
                            err = "stsc entry count out of range";
                            return false;
                        }
                        tr.stsc.resize(cnt);
                        for (uint32_t i = 0; i < cnt; ++i) {
                            const uint8_t* ep = sp + 8u + static_cast<std::size_t>(i) * 12u;
                            tr.stsc[i].first_chunk = read_be32(ep);
                            tr.stsc[i].samples_per_chunk = read_be32(ep + 4);
                            tr.stsc[i].sample_desc_idx = read_be32(ep + 8);
                            if (i > 0u && tr.stsc[i].first_chunk < tr.stsc[i - 1u].first_chunk) {
                                err = "unsorted stsc";
                                return false;
                            }
                        }
                    } else if (sc.is("stco") || sc.is("co64")) {
                        if (++seen_stco > 1) { err = "duplicate stco/co64"; return false; }
                        if (plen < 8u) { err = "truncated stco/co64"; return false; }
                        const bool is64 = sc.is("co64");
                        const uint32_t cnt = read_be32(sp + 4);
                        const uint64_t width = is64 ? 8u : 4u;
                        if (static_cast<uint64_t>(cnt) > (plen - 8u) / width) {
                            err = "stco/co64 entry count out of range";
                            return false;
                        }
                        tr.co64 = is64;
                        tr.stco_type_pos = sc.start + 4u;
                        tr.stco_entries_rel = (sc.payload_start() + 8u) - moov_start;
                        tr.chunk_offsets.resize(cnt);
                        for (uint32_t i = 0; i < cnt; ++i) {
                            const uint8_t* ep = sp + 8u + static_cast<std::size_t>(i) * width;
                            tr.chunk_offsets[i] = is64 ? read_be64(ep) : read_be32(ep);
                        }
                    } else if (sc.is("stts")) {
                        if (plen < 8u) { err = "truncated stts"; return false; }
                        const uint32_t cnt = read_be32(sp + 4);
                        if (static_cast<uint64_t>(cnt) > (plen - 8u) / 8u) {
                            err = "stts entry count out of range";
                            return false;
                        }
                        tr.stts.resize(cnt);
                        for (uint32_t i = 0; i < cnt; ++i) {
                            const uint8_t* ep = sp + 8u + static_cast<std::size_t>(i) * 8u;
                            tr.stts[i] = {read_be32(ep), read_be32(ep + 4)};
                        }
                    } else if (sc.is("ctts")) {
                        if (plen < 8u) { err = "truncated ctts"; return false; }
                        const uint8_t v = sp[0];
                        if (v > 1u) { err = "unsupported ctts version"; return false; }
                        const uint32_t cnt = read_be32(sp + 4);
                        if (static_cast<uint64_t>(cnt) > (plen - 8u) / 8u) {
                            err = "ctts entry count out of range";
                            return false;
                        }
                        tr.has_ctts = true;
                        tr.ctts_version = v;
                        tr.ctts.resize(cnt);
                        for (uint32_t i = 0; i < cnt; ++i) {
                            const uint8_t* ep = sp + 8u + static_cast<std::size_t>(i) * 8u;
                            const uint32_t c = read_be32(ep);
                            const int64_t off = (v == 0u)
                                ? static_cast<int64_t>(read_be32(ep + 4))
                                : static_cast<int64_t>(static_cast<int32_t>(read_be32(ep + 4)));
                            tr.ctts[i] = {c, off};
                        }
                    } else if (sc.is("stss")) {
                        if (plen < 8u) { err = "truncated stss"; return false; }
                        const uint32_t cnt = read_be32(sp + 4);
                        if (static_cast<uint64_t>(cnt) > (plen - 8u) / 4u) {
                            err = "stss entry count out of range";
                            return false;
                        }
                        tr.has_stss = true;
                        tr.stss.resize(cnt);
                        for (uint32_t i = 0; i < cnt; ++i) {
                            tr.stss[i] = read_be32(sp + 8u + static_cast<std::size_t>(i) * 4u);
                        }
                    }
                }
                if (tr.has_roll_sbgp != tr.has_roll_sgpd ||
                    (tr.has_roll_sbgp && tr.roll_sbgp_sample_count != tr.sample_count)) {
                    tr.has_unsupported_sbgp = true;
                }
                if (tr.is_sound && tr.const_sample_size > 0u) {
                    if (!stsd_ptr || !verify_sound_const_sample_size(stsd_ptr, stsd_len, tr.const_sample_size)) {
                        tr.sound_const_size_untrusted = true;
                    }
                }
            }
        }
    }
    return true;
}

std::size_t find_mdat_for_range(const std::vector<Box>& mdats, uint64_t off, uint64_t bytes) {
    if (mdats.empty()) return mdats.size();
    const auto it = std::upper_bound(
        mdats.begin(), mdats.end(), off,
        [](uint64_t pos, const Box& b) { return pos < b.start; });
    if (it == mdats.begin()) return mdats.size();
    const std::size_t mi = static_cast<std::size_t>((it - mdats.begin()) - 1);
    if (off >= mdats[mi].payload_start() && bytes <= mdats[mi].end() - off) return mi;
    if (mi > 0u && off >= mdats[mi - 1u].payload_start() && bytes <= mdats[mi - 1u].end() - off) {
        return mi - 1u;
    }
    return mdats.size();
}

bool build_track_chunks(const std::vector<TrackInfo>& tracks,
                        const std::vector<Box>& mdats,
                        uint64_t file_size,
                        std::vector<ChunkRef>& chunks,
                        std::string& err) {
    chunks.clear();
    for (std::size_t ti = 0; ti < tracks.size(); ++ti) {
        const auto& tr = tracks[ti];
        if (tr.chunk_offsets.empty()) {
            if (tr.sample_count != 0u) {
                err = "track has samples but no chunks";
                return false;
            }
            continue;
        }
        if (tr.stsc.empty()) { err = "track has chunks but empty stsc"; return false; }

        uint32_t sample_cursor = 0;
        const std::size_t n_chunks = tr.chunk_offsets.size();
        std::size_t se = 0;
        for (std::size_t ci = 0; ci < n_chunks; ++ci) {
            const uint32_t chunk_num_1 = static_cast<uint32_t>(ci + 1u);
            while (se + 1u < tr.stsc.size() && tr.stsc[se + 1u].first_chunk <= chunk_num_1) ++se;
            if (tr.stsc[se].first_chunk > chunk_num_1) { err = "invalid stsc first_chunk"; return false; }
            const uint32_t spc = tr.stsc[se].samples_per_chunk;
            if (static_cast<uint64_t>(sample_cursor) + spc > tr.sample_count) {
                err = "stsc sample count exceeds stsz";
                return false;
            }
            uint64_t bytes = 0;
            if (tr.const_sample_size > 0u) {
                bytes = static_cast<uint64_t>(spc) * tr.const_sample_size;
            } else {
                for (uint32_t k = 0; k < spc; ++k) bytes += tr.sample_sizes[sample_cursor + k];
            }

            const uint64_t off = tr.chunk_offsets[ci];
            if (off > file_size || bytes > file_size - off) {
                err = "chunk outside file";
                return false;
            }

            const std::size_t mdat_idx = find_mdat_for_range(mdats, off, bytes);
            if (mdat_idx == mdats.size()) {
                err = "chunk outside mdat";
                return false;
            }

            ChunkRef cr;
            cr.track_idx = ti;
            cr.chunk_idx = ci;
            cr.mdat_idx = mdat_idx;
            cr.orig_offset = off;
            cr.orig_size = bytes;
            cr.first_sample = sample_cursor;
            cr.sample_count = spc;
            cr.sample_desc_idx = tr.stsc[se].sample_desc_idx;
            cr.new_size = bytes;
            chunks.push_back(cr);
            sample_cursor += spc;
        }
        if (sample_cursor != tr.sample_count) {
            err = "stsc did not cover all samples";
            return false;
        }
    }

    std::sort(chunks.begin(), chunks.end(), [](const ChunkRef& a, const ChunkRef& b) {
        if (a.orig_offset != b.orig_offset) return a.orig_offset < b.orig_offset;
        return a.orig_size < b.orig_size;
    });
    for (std::size_t i = 1; i < chunks.size(); ++i) {
        if (chunks[i].orig_offset < chunks[i - 1u].orig_offset + chunks[i - 1u].orig_size) {
            err = "overlapping chunks in mdat";
            return false;
        }
    }
    return true;
}

bool stream_copy_range(std::ifstream& in, TempFile& out,
                       uint64_t start, uint64_t len, std::vector<char>& buf) {
    in.seekg(static_cast<std::streamoff>(start));
    uint64_t left = len;
    while (left > 0u) {
        const std::size_t n = static_cast<std::size_t>(std::min<uint64_t>(left, buf.size()));
        in.read(buf.data(), static_cast<std::streamsize>(n));
        if (!in) return false;
        if (!out.write(buf.data(), n)) return false;
        left -= n;
    }
    return true;
}

bool stream_compare_range(std::ifstream& fa, uint64_t off_a,
                          std::ifstream& fb, uint64_t off_b,
                          uint64_t len, std::vector<char>& ba, std::vector<char>& bb) {
    fa.seekg(static_cast<std::streamoff>(off_a));
    fb.seekg(static_cast<std::streamoff>(off_b));
    uint64_t left = len;
    while (left > 0u) {
        const std::size_t n = static_cast<std::size_t>(std::min<uint64_t>(left, ba.size()));
        fa.read(ba.data(), static_cast<std::streamsize>(n));
        fb.read(bb.data(), static_cast<std::streamsize>(n));
        if (!fa || !fb) return false;
        if (std::memcmp(ba.data(), bb.data(), n) != 0) return false;
        left -= n;
    }
    return true;
}

// per-track cleaning plan computed in bounded-memory parallel pass 1
struct VideoTrackPlan {
    std::vector<uint32_t> new_sizes;
    std::vector<uint8_t> shrunk_flags;
    uint32_t first_param_mod_sample = std::numeric_limits<uint32_t>::max();
    bool shrunk_any = false;
};

struct SampleLoc {
    uint64_t offset = 0;
    uint32_t size = 0;
};

bool scan_video_track_pass1(std::ifstream& in,
                            const CodecConfigInfo& ccfg,
                            const std::vector<SampleLoc>& locs,
                            const Config& cfg,
                            VideoTrackPlan& plan,
                            Stats& st) {
    const std::size_t n = locs.size();
    plan.new_sizes.resize(n);
    plan.shrunk_flags.assign(n, 0);
    plan.first_param_mod_sample = std::numeric_limits<uint32_t>::max();
    plan.shrunk_any = false;

    bool allow_dup_ps = ccfg.allow_dup_param_strip;
    std::vector<std::vector<uint8_t>> batch_raw;
    std::vector<std::size_t> batch_indices;
    std::vector<SampleResult> batch_res;

    std::size_t s = 0;
    while (s < n) {
        batch_raw.clear();
        batch_indices.clear();
        std::size_t batch_bytes = 0;

        while (s < n && batch_indices.size() < kBatchMaxSamples) {
            const uint32_t sz = locs[s].size;
            if (sz > kMaxCleanSampleBytes) {
                if (!batch_indices.empty()) break;
                plan.new_sizes[s] = sz;
                st.samples_total++;
                st.samples_skipped++;
                if (allow_dup_ps) {
                    allow_dup_ps = false;
                    plan.first_param_mod_sample = static_cast<uint32_t>(s);
                }
                ++s;
                continue;
            }
            if (!batch_indices.empty() && batch_bytes + sz > kBatchMaxBytes) break;
            std::vector<uint8_t> raw(sz);
            if (sz > 0u) {
                in.seekg(static_cast<std::streamoff>(locs[s].offset));
                in.read(reinterpret_cast<char*>(raw.data()), static_cast<std::streamsize>(sz));
                if (!in) return false;
            }
            batch_raw.push_back(std::move(raw));
            batch_indices.push_back(s);
            batch_bytes += sz;
            ++s;
        }
        if (batch_indices.empty()) continue;

        const std::size_t bsz = batch_indices.size();
        batch_res.resize(bsz);
        const bool batch_allow_dup = allow_dup_ps;

        run_parallel(bsz, cfg, [&](std::size_t i) {
            batch_res[i] = clean_sample(batch_raw[i].data(), batch_raw[i].size(),
                                        ccfg.codec, ccfg.nal_length_size,
                                        ccfg.param_sets, batch_allow_dup, cfg);
        });

        // check for first mid-stream parameter set modification in this batch
        std::size_t first_mod_in_batch = bsz;
        if (allow_dup_ps) {
            for (std::size_t i = 0; i < bsz; ++i) {
                if (batch_res[i].param_set_modified) {
                    first_mod_in_batch = i;
                    plan.first_param_mod_sample = static_cast<uint32_t>(batch_indices[i]);
                    allow_dup_ps = false;
                    break;
                }
            }
            if (first_mod_in_batch + 1u < bsz) {
                const std::size_t tail = bsz - (first_mod_in_batch + 1u);
                run_parallel(tail, cfg, [&](std::size_t k) {
                    const std::size_t i = first_mod_in_batch + 1u + k;
                    batch_res[i] = clean_sample(batch_raw[i].data(), batch_raw[i].size(),
                                                ccfg.codec, ccfg.nal_length_size,
                                                ccfg.param_sets, false, cfg);
                });
            }
        }

        for (std::size_t i = 0; i < bsz; ++i) {
            const std::size_t sidx = batch_indices[i];
            const auto& r = batch_res[i];
            st.samples_total++;
            if (!r.parsed) {
                st.samples_skipped++;
                plan.new_sizes[sidx] = locs[sidx].size;
                continue;
            }
            plan.new_sizes[sidx] = static_cast<uint32_t>(r.data.size());
            if (r.shrunk) {
                plan.shrunk_flags[sidx] = 1;
                plan.shrunk_any = true;
                st.samples_shrunk++;
                st.filler_saved_bytes += r.filler_saved_bytes;
                st.sei_filler_saved_bytes += r.sei_filler_saved_bytes;
                st.aud_saved_bytes += r.aud_saved_bytes;
                st.dup_param_saved_bytes += r.dup_param_saved_bytes;
                st.av1_td_saved_bytes += r.av1_td_saved_bytes;
                st.av1_leb128_saved_bytes += r.av1_leb128_saved_bytes;
            }
        }
    }
    return true;
}

bool stream_write_cleaned_chunk(std::ifstream& in, TempFile& tf,
                                const CodecConfigInfo& ccfg,
                                const VideoTrackPlan& plan,
                                const ChunkRef& cr,
                                const std::vector<uint32_t>& orig_sizes,
                                const Config& cfg,
                                std::vector<char>& copy_buf) {
    // fast path: if no sample in this chunk changed, stream-copy directly
    bool any_changed = false;
    for (uint32_t k = 0; k < cr.sample_count; ++k) {
        if (plan.shrunk_flags[cr.first_sample + k]) {
            any_changed = true;
            break;
        }
    }
    if (!any_changed) {
        return stream_copy_range(in, tf, cr.orig_offset, cr.orig_size, copy_buf);
    }

    uint64_t file_off = cr.orig_offset;
    uint32_t k = 0;
    std::vector<std::vector<uint8_t>> batch_raw;
    std::vector<uint32_t> batch_sidx;
    std::vector<SampleResult> batch_res;

    while (k < cr.sample_count) {
        batch_raw.clear();
        batch_sidx.clear();
        std::size_t batch_bytes = 0;

        while (k < cr.sample_count && batch_sidx.size() < kBatchMaxSamples) {
            const uint32_t sidx = cr.first_sample + k;
            const uint32_t sz = orig_sizes[sidx];
            if (!batch_sidx.empty() && batch_bytes + sz > kBatchMaxBytes) break;
            if (!plan.shrunk_flags[sidx] && batch_sidx.empty()) {
                // coalesce contiguous unchanged samples via streaming copy
                uint64_t run_bytes = sz;
                ++k;
                while (k < cr.sample_count && !plan.shrunk_flags[cr.first_sample + k]) {
                    run_bytes += orig_sizes[cr.first_sample + k];
                    ++k;
                }
                if (!stream_copy_range(in, tf, file_off, run_bytes, copy_buf)) return false;
                file_off += run_bytes;
                continue;
            }
            std::vector<uint8_t> raw(sz);
            if (sz > 0u) {
                in.seekg(static_cast<std::streamoff>(file_off));
                in.read(reinterpret_cast<char*>(raw.data()), static_cast<std::streamsize>(sz));
                if (!in) return false;
            }
            file_off += sz;
            batch_raw.push_back(std::move(raw));
            batch_sidx.push_back(sidx);
            batch_bytes += sz;
            ++k;
        }
        if (batch_sidx.empty()) continue;

        const std::size_t bsz = batch_sidx.size();
        batch_res.resize(bsz);
        run_parallel(bsz, cfg, [&](std::size_t i) {
            const uint32_t sidx = batch_sidx[i];
            if (!plan.shrunk_flags[sidx]) {
                batch_res[i].data = batch_raw[i];
                return;
            }
            const bool allow_dup = ccfg.allow_dup_param_strip && (sidx <= plan.first_param_mod_sample);
            batch_res[i] = clean_sample(batch_raw[i].data(), batch_raw[i].size(),
                                        ccfg.codec, ccfg.nal_length_size,
                                        ccfg.param_sets, allow_dup, cfg);
        });

        for (std::size_t i = 0; i < bsz; ++i) {
            const uint32_t sidx = batch_sidx[i];
            if (batch_res[i].data.size() != plan.new_sizes[sidx]) return false;
            if (!batch_res[i].data.empty() &&
                !tf.write(batch_res[i].data.data(), batch_res[i].data.size())) {
                return false;
            }
        }
    }
    return true;
}

// ============================================================================
// fMP4 (fragmented ISOBMFF) parsing and defragmentation helpers
// ============================================================================

struct TrexDefaults {
    uint32_t track_id = 0;
    uint32_t sample_desc_idx = 1;
    uint32_t sample_duration = 0;
    uint32_t sample_size = 0;
    uint32_t sample_flags = 0;
};

struct LogicalSample {
    uint64_t orig_offset = 0;
    uint32_t orig_size = 0;
    uint32_t duration = 0;
    int64_t cts = 0;
    uint64_t dts = 0;
    bool is_sync = true;
    uint8_t sdtp_byte = 0;
};

struct DefragTrack {
    std::vector<LogicalSample> samples;
    std::vector<ChunkRef> chunks;
    uint64_t expected_dts = 0;
    bool seen_fragment = false;
    bool need_sdtp = false;
};

bool parse_trex_defaults(const uint8_t* moov_data, uint64_t moov_start, const Box& mvex,
                         std::unordered_map<uint32_t, TrexDefaults>& out, std::string& err) {
    std::vector<Box> ch;
    if (!parse_boxes_mem(moov_data, moov_start, mvex.payload_start(), mvex.end(), ch)) {
        err = "malformed mvex";
        return false;
    }
    for (const auto& c : ch) {
        if (!c.is("trex")) continue;
        if (c.payload_size() < 24u) { err = "truncated trex"; return false; }
        const uint8_t* p = moov_data + (c.payload_start() - moov_start);
        TrexDefaults td;
        td.track_id = read_be32(p + 4);
        td.sample_desc_idx = read_be32(p + 8);
        if (td.sample_desc_idx == 0u) td.sample_desc_idx = 1u;
        td.sample_duration = read_be32(p + 12);
        td.sample_size = read_be32(p + 16);
        td.sample_flags = read_be32(p + 20);
        out[td.track_id] = td;
    }
    return true;
}

bool seed_initial_moov_samples(const std::vector<TrackInfo>& tracks,
                               const std::vector<Box>& mdats,
                               uint64_t file_size,
                               std::vector<DefragTrack>& dtracks,
                               std::string& err) {
    std::vector<ChunkRef> init_chunks;
    if (!build_track_chunks(tracks, mdats, file_size, init_chunks, err)) return false;

    for (std::size_t ti = 0; ti < tracks.size(); ++ti) {
        const auto& tr = tracks[ti];
        auto& dt = dtracks[ti];
        if (tr.sample_count == 0u) continue;

        // expand stts
        std::vector<uint32_t> durs;
        durs.reserve(tr.sample_count);
        for (const auto& [cnt, delta] : tr.stts) {
            if (cnt > tr.sample_count - durs.size()) { err = "stts exceeds sample_count"; return false; }
            durs.insert(durs.end(), cnt, delta);
        }
        if (durs.size() != tr.sample_count) { err = "stts sample count mismatch"; return false; }

        // expand ctts
        std::vector<int64_t> cts_vec(tr.sample_count, 0);
        if (tr.has_ctts) {
            std::size_t idx = 0;
            for (const auto& [cnt, off] : tr.ctts) {
                for (uint32_t k = 0; k < cnt && idx < tr.sample_count; ++k) {
                    cts_vec[idx++] = off;
                }
            }
        }

        // sync flags
        std::vector<uint8_t> sync(tr.sample_count, tr.has_stss ? 0u : 1u);
        if (tr.has_stss) {
            for (uint32_t sn : tr.stss) {
                if (sn >= 1u && sn <= tr.sample_count) sync[sn - 1u] = 1u;
            }
        }

        // gather track's initial chunks ordered by chunk_idx
        std::vector<const ChunkRef*> by_ci(tr.chunk_offsets.size(), nullptr);
        for (const auto& cr : init_chunks) {
            if (cr.track_idx == ti) by_ci[cr.chunk_idx] = &cr;
        }

        uint64_t cur_dts = 0;
        for (std::size_t ci = 0; ci < by_ci.size(); ++ci) {
            if (!by_ci[ci]) { err = "missing initial chunk"; return false; }
            const ChunkRef& cr = *by_ci[ci];
            if (cr.sample_count == 0u) continue;
            ChunkRef out_cr = cr;
            out_cr.chunk_idx = dt.chunks.size();
            out_cr.first_sample = static_cast<uint32_t>(dt.samples.size());
            uint64_t off = cr.orig_offset;
            for (uint32_t k = 0; k < cr.sample_count; ++k) {
                const uint32_t sidx = cr.first_sample + k;
                const uint32_t ssz = tr.const_sample_size > 0u ? tr.const_sample_size : tr.sample_sizes[sidx];
                LogicalSample ls;
                ls.orig_offset = off;
                ls.orig_size = ssz;
                ls.duration = durs[sidx];
                ls.cts = cts_vec[sidx];
                ls.dts = cur_dts;
                ls.is_sync = sync[sidx] != 0u;
                dt.samples.push_back(ls);
                cur_dts += ls.duration;
                off += ssz;
            }
            dt.chunks.push_back(out_cr);
        }
        dt.expected_dts = cur_dts;
    }
    return true;
}

bool parse_moof_fragments(std::ifstream& in,
                          const std::vector<Box>& top,
                          const std::vector<Box>& mdats,
                          uint64_t file_size,
                          const std::vector<TrackInfo>& tracks,
                          const std::unordered_map<uint32_t, TrexDefaults>& trex_map,
                          std::vector<DefragTrack>& dtracks,
                          uint64_t& moof_count,
                          std::string& err) {
    std::unordered_map<uint32_t, std::size_t> track_idx_by_id;
    for (std::size_t i = 0; i < tracks.size(); ++i) {
        if (tracks[i].track_id == 0u || !track_idx_by_id.emplace(tracks[i].track_id, i).second) {
            err = "invalid or duplicate track_ID";
            return false;
        }
    }

    moof_count = 0;
    std::vector<uint8_t> moof_buf;

    for (const auto& tb : top) {
        if (!tb.is("moof")) continue;
        if (tb.total_size > kMaxMoofBytes) { err = "moof too large"; return false; }
        ++moof_count;

        moof_buf.resize(static_cast<std::size_t>(tb.total_size));
        in.seekg(static_cast<std::streamoff>(tb.start));
        in.read(reinterpret_cast<char*>(moof_buf.data()), static_cast<std::streamsize>(moof_buf.size()));
        if (!in) { err = "cannot read moof"; return false; }

        SpecialBoxFlags mflags;
        scan_special_boxes_mem(moof_buf.data(), tb.start, tb, 0, mflags);
        if (mflags.has_drm || mflags.has_iloc || mflags.has_c2pa || mflags.has_gps) {
            err = "unsupported special box inside moof";
            return false;
        }

        std::vector<Box> moof_ch;
        if (!parse_boxes_mem(moof_buf.data(), tb.start, tb.payload_start(), tb.end(), moof_ch)) {
            err = "malformed moof";
            return false;
        }

        uint64_t prev_traf_end = tb.start;
        bool has_prev_traf = false;

        for (const auto& mc : moof_ch) {
            if (mc.is("mfhd") || is_removable_padding_mem(moof_buf.data(), tb.start, mc)) continue;
            if (!mc.is("traf")) {
                err = "unsupported box inside moof";
                return false;
            }
            std::vector<Box> traf_ch;
            if (!parse_boxes_mem(moof_buf.data(), tb.start, mc.payload_start(), mc.end(), traf_ch)) {
                err = "malformed traf";
                return false;
            }

            bool has_tfhd = false;
            bool has_tfdt = false;
            uint64_t tfdt_val = 0;
            uint32_t tfhd_flags = 0;
            uint32_t track_id = 0;
            uint64_t base_offset = tb.start;
            uint32_t sample_desc_idx = 1;
            uint32_t def_dur = 0;
            uint32_t def_sz = 0;
            uint32_t def_flags = 0;

            for (const auto& tc : traf_ch) {
                if (tc.is("trun") || is_removable_padding_mem(moof_buf.data(), tb.start, tc)) continue;
                if (!tc.is("tfhd") && !tc.is("tfdt")) {
                    err = "unsupported box inside traf";
                    return false;
                }
                if (tc.is("tfhd")) {
                    if (has_tfhd || tc.payload_size() < 8u) { err = "invalid tfhd"; return false; }
                    has_tfhd = true;
                    const uint8_t* p = moof_buf.data() + (tc.payload_start() - tb.start);
                    const uint64_t plen = tc.payload_size();
                    tfhd_flags = read_be32(p) & 0xFFFFFFu;
                    track_id = read_be32(p + 4);
                    if (tfhd_flags & 0x010000u) {
                        err = "duration-is-empty fragment unsupported";
                        return false;
                    }
                    const auto tx_it = trex_map.find(track_id);
                    if (tx_it != trex_map.end()) {
                        sample_desc_idx = tx_it->second.sample_desc_idx;
                        def_dur = tx_it->second.sample_duration;
                        def_sz = tx_it->second.sample_size;
                        def_flags = tx_it->second.sample_flags;
                    }

                    uint64_t pos = 8u;
                    if (tfhd_flags & 0x000001u) {
                        if (pos + 8u > plen) { err = "truncated tfhd base_data_offset"; return false; }
                        base_offset = read_be64(p + pos);
                        pos += 8u;
                    } else if (tfhd_flags & 0x020000u) {
                        base_offset = tb.start;
                    } else if (has_prev_traf) {
                        base_offset = prev_traf_end;
                    } else {
                        base_offset = tb.start;
                    }
                    if (tfhd_flags & 0x000002u) {
                        if (pos + 4u > plen) { err = "truncated tfhd sample_desc_idx"; return false; }
                        sample_desc_idx = read_be32(p + pos);
                        if (sample_desc_idx == 0u) sample_desc_idx = 1u;
                        pos += 4u;
                    }
                    if (tfhd_flags & 0x000008u) {
                        if (pos + 4u > plen) { err = "truncated tfhd default_duration"; return false; }
                        def_dur = read_be32(p + pos);
                        pos += 4u;
                    }
                    if (tfhd_flags & 0x000010u) {
                        if (pos + 4u > plen) { err = "truncated tfhd default_size"; return false; }
                        def_sz = read_be32(p + pos);
                        pos += 4u;
                    }
                    if (tfhd_flags & 0x000020u) {
                        if (pos + 4u > plen) { err = "truncated tfhd default_flags"; return false; }
                        def_flags = read_be32(p + pos);
                    }
                } else if (tc.is("tfdt")) {
                    if (has_tfdt || tc.payload_size() < 8u) { err = "invalid tfdt"; return false; }
                    has_tfdt = true;
                    const uint8_t* p = moof_buf.data() + (tc.payload_start() - tb.start);
                    const uint8_t v = p[0];
                    if (v == 0u) {
                        tfdt_val = read_be32(p + 4);
                    } else if (v == 1u) {
                        if (tc.payload_size() < 12u) { err = "truncated tfdt v1"; return false; }
                        tfdt_val = read_be64(p + 4);
                    } else {
                        err = "unsupported tfdt version";
                        return false;
                    }
                }
            }

            if (!has_tfhd) { err = "traf missing tfhd"; return false; }
            const auto tid_it = track_idx_by_id.find(track_id);
            if (tid_it == track_idx_by_id.end()) { err = "traf references unknown track_ID"; return false; }
            const std::size_t ti = tid_it->second;
            auto& dt = dtracks[ti];

            if (has_tfdt && tfdt_val != dt.expected_dts) {
                err = "non-zero initial tfdt or fragment timeline gap";
                return false;
            }
            dt.seen_fragment = true;

            uint64_t prev_trun_end = base_offset;
            bool first_trun = true;

            for (const auto& tc : traf_ch) {
                if (!tc.is("trun")) continue;
                const uint8_t* p = moof_buf.data() + (tc.payload_start() - tb.start);
                const uint64_t plen = tc.payload_size();
                if (plen < 8u) { err = "truncated trun"; return false; }
                const uint8_t v = p[0];
                if (v > 1u) { err = "unsupported trun version"; return false; }
                const uint32_t flags = read_be32(p) & 0xFFFFFFu;
                const uint32_t count = read_be32(p + 4);
                if (dt.samples.size() + count > kMaxSamplesPerTrack) {
                    err = "excessive sample count in trun";
                    return false;
                }

                uint64_t pos = 8u;
                uint64_t sample_off = first_trun ? base_offset : prev_trun_end;
                if (flags & 0x000001u) {
                    if (pos + 4u > plen) { err = "truncated trun data_offset"; return false; }
                    const int32_t rel = static_cast<int32_t>(read_be32(p + pos));
                    pos += 4u;
                    if (rel < 0) {
                        const uint64_t mag = static_cast<uint64_t>(-static_cast<int64_t>(rel));
                        if (mag > base_offset) { err = "negative trun data_offset underflow"; return false; }
                        sample_off = base_offset - mag;
                    } else {
                        if (static_cast<uint64_t>(rel) > std::numeric_limits<uint64_t>::max() - base_offset) {
                            err = "trun data_offset overflow";
                            return false;
                        }
                        sample_off = base_offset + static_cast<uint64_t>(rel);
                    }
                }
                first_trun = false;

                uint32_t first_sflags = def_flags;
                if (flags & 0x000004u) {
                    if (pos + 4u > plen) { err = "truncated trun first_sample_flags"; return false; }
                    first_sflags = read_be32(p + pos);
                    pos += 4u;
                }

                const uint64_t per_sample_bytes =
                    ((flags & 0x100u) ? 4u : 0u) +
                    ((flags & 0x200u) ? 4u : 0u) +
                    ((flags & 0x400u) ? 4u : 0u) +
                    ((flags & 0x800u) ? 4u : 0u);
                if (per_sample_bytes > 0u && static_cast<uint64_t>(count) > (plen - pos) / per_sample_bytes) {
                    err = "trun sample entries out of range";
                    return false;
                }

                if (count == 0u) continue;

                const uint64_t chunk_start = sample_off;
                const uint32_t chunk_first_sample = static_cast<uint32_t>(dt.samples.size());
                uint64_t chunk_bytes = 0;

                dt.samples.reserve(dt.samples.size() + count);
                for (uint32_t i = 0; i < count; ++i) {
                    uint32_t dur = def_dur;
                    uint32_t sz = def_sz;
                    uint32_t sf = (i == 0u && (flags & 0x000004u)) ? first_sflags : def_flags;
                    int64_t cts = 0;

                    if (flags & 0x100u) { dur = read_be32(p + pos); pos += 4u; }
                    if (flags & 0x200u) { sz = read_be32(p + pos); pos += 4u; }
                    if (flags & 0x400u) { sf = read_be32(p + pos); pos += 4u; }
                    if (flags & 0x800u) {
                        const uint32_t raw_cts = read_be32(p + pos);
                        pos += 4u;
                        cts = (v == 0u) ? static_cast<int64_t>(raw_cts)
                                        : static_cast<int64_t>(static_cast<int32_t>(raw_cts));
                    }

                    if (sample_off > file_size || sz > file_size - sample_off) {
                        err = "fragment sample outside file";
                        return false;
                    }
                    if ((sf & 0x000EFFFFu) != 0u) {
                        err = "unsupported fragment sample padding or degradation priority";
                        return false;
                    }
                    LogicalSample ls;
                    ls.orig_offset = sample_off;
                    ls.orig_size = sz;
                    ls.duration = dur;
                    ls.cts = cts;
                    ls.dts = dt.expected_dts;
                    ls.is_sync = (sf & 0x00010000u) == 0u;
                    const uint8_t dep = static_cast<uint8_t>((sf >> 20u) & 0xFFu);
                    ls.sdtp_byte = dep;
                    const uint8_t dep_on = static_cast<uint8_t>((static_cast<unsigned>(dep) >> 4u) & 0x03u);
                    if ((dep & 0xCFu) != 0u || (ls.is_sync && dep_on == 1u) || (!ls.is_sync && dep_on == 2u)) {
                        dt.need_sdtp = true;
                    }
                    dt.samples.push_back(ls);

                    sample_off += sz;
                    chunk_bytes += sz;
                    dt.expected_dts += dur;
                }

                const std::size_t mdat_idx = find_mdat_for_range(mdats, chunk_start, chunk_bytes);
                if (mdat_idx == mdats.size()) {
                    err = "fragment chunk outside mdat";
                    return false;
                }

                ChunkRef cr;
                cr.track_idx = ti;
                cr.chunk_idx = dt.chunks.size();
                cr.mdat_idx = mdat_idx;
                cr.orig_offset = chunk_start;
                cr.orig_size = chunk_bytes;
                cr.first_sample = chunk_first_sample;
                cr.sample_count = count;
                cr.sample_desc_idx = sample_desc_idx;
                cr.new_size = chunk_bytes;
                dt.chunks.push_back(cr);

                prev_trun_end = sample_off;
                prev_traf_end = sample_off;
                has_prev_traf = true;
            }
        }
    }
    return true;
}

std::vector<uint8_t> patch_mvhd_duration(const uint8_t* orig_box, std::size_t orig_len,
                                         uint64_t hdr_size, uint64_t new_dur) {
    const uint8_t* p = orig_box + hdr_size;
    const std::size_t plen = orig_len - static_cast<std::size_t>(hdr_size);
    const uint8_t v = p[0];
    if (v == 0u && new_dur <= std::numeric_limits<uint32_t>::max()) {
        std::vector<uint8_t> payload(p, p + plen);
        write_be32(payload.data() + 16, static_cast<uint32_t>(new_dur));
        return wrap_box("mvhd", payload);
    }
    if (v == 1u) {
        std::vector<uint8_t> payload(p, p + plen);
        write_be64(payload.data() + 24, new_dur);
        return wrap_box("mvhd", payload);
    }
    // upgrade v0 -> v1
    std::vector<uint8_t> payload;
    payload.reserve(plen + 12u);
    payload.push_back(1u);
    payload.insert(payload.end(), p + 1, p + 4);
    append_be64(payload, read_be32(p + 4));
    append_be64(payload, read_be32(p + 8));
    append_be32(payload, read_be32(p + 12));
    append_be64(payload, new_dur);
    payload.insert(payload.end(), p + 20, p + plen);
    return wrap_box("mvhd", payload);
}

std::vector<uint8_t> patch_tkhd_duration(const uint8_t* orig_box, std::size_t orig_len,
                                         uint64_t hdr_size, uint64_t new_dur) {
    const uint8_t* p = orig_box + hdr_size;
    const std::size_t plen = orig_len - static_cast<std::size_t>(hdr_size);
    const uint8_t v = p[0];
    if (v == 0u && new_dur <= std::numeric_limits<uint32_t>::max()) {
        std::vector<uint8_t> payload(p, p + plen);
        write_be32(payload.data() + 20, static_cast<uint32_t>(new_dur));
        return wrap_box("tkhd", payload);
    }
    if (v == 1u) {
        std::vector<uint8_t> payload(p, p + plen);
        write_be64(payload.data() + 28, new_dur);
        return wrap_box("tkhd", payload);
    }
    // upgrade v0 -> v1
    std::vector<uint8_t> payload;
    payload.reserve(plen + 12u);
    payload.push_back(1u);
    payload.insert(payload.end(), p + 1, p + 4);
    append_be64(payload, read_be32(p + 4));
    append_be64(payload, read_be32(p + 8));
    append_be32(payload, read_be32(p + 12));
    append_be32(payload, read_be32(p + 16));
    append_be64(payload, new_dur);
    payload.insert(payload.end(), p + 24, p + plen);
    return wrap_box("tkhd", payload);
}

std::vector<uint8_t> patch_mdhd_duration(const uint8_t* orig_box, std::size_t orig_len,
                                         uint64_t hdr_size, uint64_t new_dur) {
    const uint8_t* p = orig_box + hdr_size;
    const std::size_t plen = orig_len - static_cast<std::size_t>(hdr_size);
    const uint8_t v = p[0];
    if (v == 0u && new_dur <= std::numeric_limits<uint32_t>::max()) {
        std::vector<uint8_t> payload(p, p + plen);
        write_be32(payload.data() + 16, static_cast<uint32_t>(new_dur));
        return wrap_box("mdhd", payload);
    }
    if (v == 1u) {
        std::vector<uint8_t> payload(p, p + plen);
        write_be64(payload.data() + 24, new_dur);
        return wrap_box("mdhd", payload);
    }
    // upgrade v0 -> v1
    std::vector<uint8_t> payload;
    payload.reserve(plen + 12u);
    payload.push_back(1u);
    payload.insert(payload.end(), p + 1, p + 4);
    append_be64(payload, read_be32(p + 4));
    append_be64(payload, read_be32(p + 8));
    append_be32(payload, read_be32(p + 12));
    append_be64(payload, new_dur);
    payload.insert(payload.end(), p + 20, p + plen);
    return wrap_box("mdhd", payload);
}

std::vector<uint8_t> build_elst_box(const std::vector<ElstEntry>& entries) {
    bool need_v1 = false;
    for (const auto& e : entries) {
        if (e.segment_duration > std::numeric_limits<uint32_t>::max() ||
            e.media_time < std::numeric_limits<int32_t>::min() ||
            e.media_time > std::numeric_limits<int32_t>::max()) {
            need_v1 = true;
            break;
        }
    }
    std::vector<uint8_t> payload;
    payload.reserve(8u + entries.size() * (need_v1 ? 20u : 12u));
    payload.push_back(need_v1 ? 1u : 0u);
    payload.push_back(0u);
    payload.push_back(0u);
    payload.push_back(0u);
    append_be32(payload, static_cast<uint32_t>(entries.size()));
    for (const auto& e : entries) {
        if (need_v1) {
            append_be64(payload, e.segment_duration);
            append_be64(payload, static_cast<uint64_t>(e.media_time));
        } else {
            append_be32(payload, static_cast<uint32_t>(e.segment_duration));
            append_be32(payload, static_cast<uint32_t>(static_cast<int32_t>(e.media_time)));
        }
        append_be32(payload, e.media_rate);
    }
    return wrap_box("elst", payload);
}

uint64_t track_media_duration(const DefragTrack& dt) {
    int64_t max_pts_end = 0;
    for (const auto& s : dt.samples) {
        const int64_t end = static_cast<int64_t>(s.dts) + s.cts + static_cast<int64_t>(s.duration);
        if (end > max_pts_end) max_pts_end = end;
    }
    const uint64_t pres_end = (max_pts_end > 0) ? static_cast<uint64_t>(max_pts_end) : 0u;
    return std::max(dt.expected_dts, pres_end);
}

bool has_ambiguous_short_elst(const TrackInfo& tr, const DefragTrack& dt, uint32_t mvhd_timescale) {
    if (!dt.seen_fragment || !tr.has_elst || tr.elst.empty()) return false;
    if (tr.media_timescale == 0u || mvhd_timescale == 0u) return true;
    for (const auto& e : tr.elst) {
        if (e.segment_duration == 0u && e.media_time >= 0) return false;
    }
    const uint64_t media_dur = track_media_duration(dt);
    if (media_dur == 0u) return false;
    uint64_t max_covered_media = 0;
    for (const auto& e : tr.elst) {
        if (e.media_time < 0) continue;
        if (e.media_rate != 0x00010000u) return true;
        uint64_t span = 0;
        if (!mul_div_ceil_u64(e.segment_duration, tr.media_timescale, mvhd_timescale, span)) return true;
        const uint64_t end_media = static_cast<uint64_t>(e.media_time) + span;
        if (end_media > max_covered_media) max_covered_media = end_media;
    }
    return max_covered_media + 1u < media_dur;
}

bool compute_resolved_elst(const TrackInfo& tr, const DefragTrack& dt,
                           uint32_t mvhd_timescale,
                           std::vector<ElstEntry>& out_elst,
                           uint64_t& out_tkhd_dur) {
    const uint64_t media_dur = track_media_duration(dt);
    const int64_t max_pts_end = static_cast<int64_t>(media_dur);

    if (!tr.has_elst || tr.elst.empty()) {
        out_elst.clear();
        if (tr.media_timescale == 0u) return false;
        return mul_div_ceil_u64(media_dur, mvhd_timescale, tr.media_timescale, out_tkhd_dur);
    }

    out_elst = tr.elst;
    uint64_t sum_seg = 0;
    for (auto& e : out_elst) {
        if (e.segment_duration == 0u && e.media_time >= 0) {
            if (tr.media_timescale == 0u) return false;
            const uint64_t rem = (max_pts_end > e.media_time)
                ? static_cast<uint64_t>(max_pts_end - e.media_time)
                : 0u;
            uint64_t seg = 0;
            if (!mul_div_ceil_u64(rem, mvhd_timescale, tr.media_timescale, seg)) return false;
            e.segment_duration = seg;
        }
        sum_seg += e.segment_duration;
    }
    out_tkhd_dur = sum_seg;
    return true;
}

bool rebuild_stbl_box(const uint8_t* moov_data, uint64_t moov_start, const Box& orig_stbl,
                      const TrackInfo& tr,
                      const DefragTrack& dt, const std::vector<uint32_t>& final_sizes,
                      bool use_co64, bool strip_pad,
                      std::vector<uint8_t>& out_stbl, uint64_t& out_stco_entries_rel_in_stbl) {
    std::vector<Box> ch;
    if (!parse_boxes_mem(moov_data, moov_start, orig_stbl.payload_start(), orig_stbl.end(), ch)) {
        return false;
    }

    const uint8_t* stsd_ptr = nullptr;
    std::size_t stsd_len = 0;
    std::vector<uint8_t> body;
    for (const auto& c : ch) {
        if (strip_pad && is_removable_padding_mem(moov_data, moov_start, c)) continue;
        // drop old sample tables that are rebuilt below
        if (c.is("stts") || c.is("ctts") || c.is("stss") || c.is("sdtp") ||
            c.is("sbgp") || c.is("stsc") || c.is("stsz") || c.is("stco") ||
            c.is("co64") || c.is("cslg")) {
            continue;
        }
        if (c.is("stsd")) {
            stsd_ptr = moov_data + (c.payload_start() - moov_start);
            stsd_len = static_cast<std::size_t>(c.payload_size());
        }
        const uint8_t* p = moov_data + (c.start - moov_start);
        body.insert(body.end(), p, p + c.total_size);
    }

    // 1. stts (run-length encoded sample durations)
    {
        std::vector<std::pair<uint32_t, uint32_t>> runs;
        for (const auto& s : dt.samples) {
            if (!runs.empty() && runs.back().second == s.duration) {
                runs.back().first++;
            } else {
                runs.emplace_back(1u, s.duration);
            }
        }
        std::vector<uint8_t> p;
        p.reserve(8u + runs.size() * 8u);
        append_be32(p, 0u);
        append_be32(p, static_cast<uint32_t>(runs.size()));
        for (const auto& [cnt, delta] : runs) {
            append_be32(p, cnt);
            append_be32(p, delta);
        }
        const auto box = wrap_box("stts", p);
        body.insert(body.end(), box.begin(), box.end());
    }

    // 2. ctts (only if any sample has non-zero composition offset)
    {
        bool any_nonzero = false;
        bool any_negative = false;
        for (const auto& s : dt.samples) {
            if (s.cts != 0) any_nonzero = true;
            if (s.cts < 0) any_negative = true;
        }
        if (any_nonzero) {
            std::vector<std::pair<uint32_t, int64_t>> runs;
            for (const auto& s : dt.samples) {
                if (any_negative) {
                    if (s.cts < std::numeric_limits<int32_t>::min() ||
                        s.cts > std::numeric_limits<int32_t>::max()) {
                        return false;
                    }
                } else if (s.cts > std::numeric_limits<uint32_t>::max()) {
                    return false;
                }
                if (!runs.empty() && runs.back().second == s.cts) {
                    runs.back().first++;
                } else {
                    runs.emplace_back(1u, s.cts);
                }
            }
            std::vector<uint8_t> p;
            p.reserve(8u + runs.size() * 8u);
            p.push_back(any_negative ? 1u : 0u);
            p.push_back(0u);
            p.push_back(0u);
            p.push_back(0u);
            append_be32(p, static_cast<uint32_t>(runs.size()));
            for (const auto& [cnt, off] : runs) {
                append_be32(p, cnt);
                if (any_negative) append_be32(p, static_cast<uint32_t>(static_cast<int32_t>(off)));
                else append_be32(p, static_cast<uint32_t>(off));
            }
            const auto box = wrap_box("ctts", p);
            body.insert(body.end(), box.begin(), box.end());
        }
    }

    // 3. stss (only when not all samples are sync samples)
    {
        bool any_nonsync = false;
        std::vector<uint32_t> syncs;
        for (std::size_t i = 0; i < dt.samples.size(); ++i) {
            if (dt.samples[i].is_sync) syncs.push_back(static_cast<uint32_t>(i + 1u));
            else any_nonsync = true;
        }
        if (any_nonsync) {
            std::vector<uint8_t> p;
            p.reserve(8u + syncs.size() * 4u);
            append_be32(p, 0u);
            append_be32(p, static_cast<uint32_t>(syncs.size()));
            for (uint32_t sn : syncs) append_be32(p, sn);
            const auto box = wrap_box("stss", p);
            body.insert(body.end(), box.begin(), box.end());
        }
    }

    // 3b. sdtp (emit when fragment sample_flags carry non-trivial dependency/leading info)
    if (dt.need_sdtp) {
        std::vector<uint8_t> p;
        p.reserve(4u + dt.samples.size());
        append_be32(p, 0u);
        for (const auto& s : dt.samples) p.push_back(s.sdtp_byte);
        const auto box = wrap_box("sdtp", p);
        body.insert(body.end(), box.begin(), box.end());
    }

    // 3c. sbgp (extend uniform roll group to cover all defragmented samples)
    if (tr.has_roll_sbgp) {
        std::vector<uint8_t> p;
        p.reserve(20u);
        append_be32(p, 0u);
        static constexpr uint8_t kRoll[4] = {'r', 'o', 'l', 'l'};
        p.insert(p.end(), kRoll, kRoll + 4);
        append_be32(p, 1u);
        append_be32(p, static_cast<uint32_t>(dt.samples.size()));
        append_be32(p, tr.roll_sbgp_group_idx);
        const auto box = wrap_box("sbgp", p);
        body.insert(body.end(), box.begin(), box.end());
    }

    // 4. stsc (run-length encoded chunks)
    {
        std::vector<StscEntry> runs;
        for (std::size_t ci = 0; ci < dt.chunks.size(); ++ci) {
            const uint32_t spc = dt.chunks[ci].sample_count;
            const uint32_t sdi = dt.chunks[ci].sample_desc_idx;
            if (runs.empty() || runs.back().samples_per_chunk != spc || runs.back().sample_desc_idx != sdi) {
                runs.push_back({static_cast<uint32_t>(ci + 1u), spc, sdi});
            }
        }
        std::vector<uint8_t> p;
        p.reserve(8u + runs.size() * 12u);
        append_be32(p, 0u);
        append_be32(p, static_cast<uint32_t>(runs.size()));
        for (const auto& e : runs) {
            append_be32(p, e.first_chunk);
            append_be32(p, e.samples_per_chunk);
            append_be32(p, e.sample_desc_idx);
        }
        const auto box = wrap_box("stsc", p);
        body.insert(body.end(), box.begin(), box.end());
    }

    // 5. stsz (keep explicit table for cleanable video and for sound tracks unless stsd confirms exact PCM size)
    {
        bool all_const = !tr.cleanable_video && !final_sizes.empty() && final_sizes[0] != 0u;
        for (std::size_t i = 1; i < final_sizes.size() && all_const; ++i) {
            if (final_sizes[i] != final_sizes[0]) all_const = false;
        }
        if (all_const && tr.is_sound) {
            if (!stsd_ptr || !verify_sound_const_sample_size(stsd_ptr, stsd_len, final_sizes[0])) {
                all_const = false;
            }
        }
        std::vector<uint8_t> p;
        append_be32(p, 0u);
        if (all_const) {
            append_be32(p, final_sizes[0]);
            append_be32(p, static_cast<uint32_t>(final_sizes.size()));
        } else {
            p.reserve(12u + final_sizes.size() * 4u);
            append_be32(p, 0u);
            append_be32(p, static_cast<uint32_t>(final_sizes.size()));
            for (uint32_t sz : final_sizes) append_be32(p, sz);
        }
        const auto box = wrap_box("stsz", p);
        body.insert(body.end(), box.begin(), box.end());
    }

    // 6. stco or co64 (placeholder zeros, patched once final file offsets are computed)
    const uint64_t stco_box_off_in_body = body.size();
    {
        const std::size_t width = use_co64 ? 8u : 4u;
        std::vector<uint8_t> p(8u + dt.chunks.size() * width, 0u);
        write_be32(p.data() + 4, static_cast<uint32_t>(dt.chunks.size()));
        const auto box = use_co64 ? wrap_box("co64", p) : wrap_box("stco", p);
        const uint64_t box_hdr_len = (box.size() - p.size());
        body.insert(body.end(), box.begin(), box.end());
        out_stbl = wrap_box("stbl", body);
        const uint64_t stbl_hdr_len = out_stbl.size() - body.size();
        out_stco_entries_rel_in_stbl = stbl_hdr_len + stco_box_off_in_body + box_hdr_len + 8u;
    }
    return true;
}

bool rebuild_defrag_moov(const uint8_t* moov_orig, uint64_t moov_start, const Box& moov_box,
                         const std::vector<TrackInfo>& tracks,
                         const std::vector<DefragTrack>& dtracks,
                         const std::vector<std::vector<uint32_t>>& final_sizes,
                         uint32_t mvhd_timescale, bool use_co64, bool strip_pad,
                         std::vector<uint8_t>& out_moov,
                         std::vector<uint64_t>& out_stco_entries_rel) {
    std::vector<Box> moov_ch;
    if (!parse_boxes_mem(moov_orig, moov_start, moov_box.payload_start(), moov_box.end(), moov_ch)) {
        return false;
    }

    // precompute resolved elst and tkhd durations for every track
    std::vector<std::vector<ElstEntry>> resolved_elsts(tracks.size());
    std::vector<uint64_t> tkhd_durs(tracks.size(), 0);
    uint64_t max_mvhd_dur = 0;
    for (std::size_t ti = 0; ti < tracks.size(); ++ti) {
        if (!compute_resolved_elst(tracks[ti], dtracks[ti], mvhd_timescale,
                                   resolved_elsts[ti], tkhd_durs[ti])) {
            return false;
        }
        if (tkhd_durs[ti] > max_mvhd_dur) max_mvhd_dur = tkhd_durs[ti];
    }

    std::vector<uint8_t> moov_body;
    out_stco_entries_rel.assign(tracks.size(), 0);
    std::size_t ti = 0;

    auto strip_nested_box = [&](const Box& b) -> std::vector<uint8_t> {
        const uint8_t* ptr = moov_orig + (b.start - moov_start);
        if (!strip_pad) return std::vector<uint8_t>(ptr, ptr + b.total_size);
        MoovStripPlan plan;
        std::vector<Box> anc = {b};
        collect_moov_padding(moov_orig, moov_start, b, b.payload_start(), anc, plan, 0);
        if (b.is("meta") && b.payload_size() >= 12u) {
            const uint8_t* mp = moov_orig + (b.payload_start() - moov_start);
            std::vector<Box> probe;
            if (read_be32(mp) == 0u &&
                parse_boxes_mem(moov_orig, moov_start, b.payload_start() + 4u, b.end(), probe)) {
                plan = {};
                anc = {b};
                collect_moov_padding(moov_orig, moov_start, b, b.payload_start() + 4u, anc, plan, 0);
            }
        }
        plan.finalize();
        if (plan.removed.empty()) return std::vector<uint8_t>(ptr, ptr + b.total_size);
        const uint64_t b_rel = b.start - moov_start;
        std::vector<uint8_t> res;
        res.reserve(static_cast<std::size_t>(b.total_size));
        uint64_t cur = b_rel;
        for (const auto& [rstart, rlen] : plan.removed) {
            if (rstart > cur) {
                res.insert(res.end(), moov_orig + cur, moov_orig + rstart);
            }
            cur = rstart + rlen;
        }
        if (cur < b_rel + b.total_size) {
            res.insert(res.end(), moov_orig + cur, moov_orig + b_rel + b.total_size);
        }
        for (const auto& [rel, dec] : plan.dec_by_rel) {
            const Box& bx = plan.box_by_rel.at(rel);
            if (!bx.explicit_size) continue;
            const uint64_t npos = plan.shift(rel) - plan.shift(b_rel);
            const uint64_t nsz = bx.total_size - dec;
            if (bx.header_size == 16u) write_be64(res.data() + npos + 8u, nsz);
            else write_be32(res.data() + npos, static_cast<uint32_t>(nsz));
        }
        return res;
    };

    for (const auto& mc : moov_ch) {
        if (strip_pad && is_removable_padding_mem(moov_orig, moov_start, mc)) continue;
        if (mc.is("mvex")) continue; // remove fragment extends header

        if (mc.is("mvhd")) {
            const auto b = patch_mvhd_duration(moov_orig + (mc.start - moov_start),
                                               static_cast<std::size_t>(mc.total_size),
                                               mc.header_size, max_mvhd_dur);
            moov_body.insert(moov_body.end(), b.begin(), b.end());
            continue;
        }

        if (!mc.is("trak")) {
            const auto b = strip_nested_box(mc);
            moov_body.insert(moov_body.end(), b.begin(), b.end());
            continue;
        }

        if (ti >= tracks.size()) return false;
        std::vector<Box> trak_ch;
        if (!parse_boxes_mem(moov_orig, moov_start, mc.payload_start(), mc.end(), trak_ch)) return false;

        std::vector<uint8_t> trak_body;
        uint64_t stco_rel_in_trak_body = 0;
        bool found_stbl = false;

        for (const auto& tc : trak_ch) {
            if (strip_pad && is_removable_padding_mem(moov_orig, moov_start, tc)) continue;
            if (tc.is("tkhd")) {
                const auto b = patch_tkhd_duration(moov_orig + (tc.start - moov_start),
                                                   static_cast<std::size_t>(tc.total_size),
                                                   tc.header_size, tkhd_durs[ti]);
                trak_body.insert(trak_body.end(), b.begin(), b.end());
            } else if (tc.is("edts") && tracks[ti].has_elst) {
                std::vector<Box> edts_ch;
                if (!parse_boxes_mem(moov_orig, moov_start, tc.payload_start(), tc.end(), edts_ch)) {
                    return false;
                }
                std::vector<uint8_t> edts_body;
                for (const auto& ec : edts_ch) {
                    if (strip_pad && is_removable_padding_mem(moov_orig, moov_start, ec)) continue;
                    if (ec.is("elst")) {
                        const auto eb = build_elst_box(resolved_elsts[ti]);
                        edts_body.insert(edts_body.end(), eb.begin(), eb.end());
                    } else {
                        const uint8_t* p = moov_orig + (ec.start - moov_start);
                        edts_body.insert(edts_body.end(), p, p + ec.total_size);
                    }
                }
                const auto edts_box = wrap_box("edts", edts_body);
                trak_body.insert(trak_body.end(), edts_box.begin(), edts_box.end());
            } else if (tc.is("mdia")) {
                std::vector<Box> mdia_ch;
                if (!parse_boxes_mem(moov_orig, moov_start, tc.payload_start(), tc.end(), mdia_ch)) {
                    return false;
                }
                std::vector<uint8_t> mdia_body;
                uint64_t stco_rel_in_mdia_body = 0;

                for (const auto& mdc : mdia_ch) {
                    if (strip_pad && is_removable_padding_mem(moov_orig, moov_start, mdc)) continue;
                    if (mdc.is("mdhd")) {
                        const auto b = patch_mdhd_duration(moov_orig + (mdc.start - moov_start),
                                                           static_cast<std::size_t>(mdc.total_size),
                                                           mdc.header_size, track_media_duration(dtracks[ti]));
                        mdia_body.insert(mdia_body.end(), b.begin(), b.end());
                    } else if (mdc.is("minf")) {
                        std::vector<Box> minf_ch;
                        if (!parse_boxes_mem(moov_orig, moov_start, mdc.payload_start(), mdc.end(), minf_ch)) {
                            return false;
                        }
                        std::vector<uint8_t> minf_body;
                        uint64_t stco_rel_in_minf_body = 0;

                        for (const auto& mnc : minf_ch) {
                            if (strip_pad && is_removable_padding_mem(moov_orig, moov_start, mnc)) continue;
                            if (mnc.is("stbl")) {
                                std::vector<uint8_t> stbl_box;
                                uint64_t stco_rel_in_stbl = 0;
                                if (!rebuild_stbl_box(moov_orig, moov_start, mnc, tracks[ti], dtracks[ti],
                                                      final_sizes[ti], use_co64, strip_pad,
                                                      stbl_box, stco_rel_in_stbl)) {
                                    return false;
                                }
                                stco_rel_in_minf_body = minf_body.size() + stco_rel_in_stbl;
                                found_stbl = true;
                                minf_body.insert(minf_body.end(), stbl_box.begin(), stbl_box.end());
                            } else {
                                const uint8_t* p = moov_orig + (mnc.start - moov_start);
                                minf_body.insert(minf_body.end(), p, p + mnc.total_size);
                            }
                        }
                        const auto minf_box = wrap_box("minf", minf_body);
                        const uint64_t minf_hdr = minf_box.size() - minf_body.size();
                        stco_rel_in_mdia_body = mdia_body.size() + minf_hdr + stco_rel_in_minf_body;
                        mdia_body.insert(mdia_body.end(), minf_box.begin(), minf_box.end());
                    } else {
                        const uint8_t* p = moov_orig + (mdc.start - moov_start);
                        mdia_body.insert(mdia_body.end(), p, p + mdc.total_size);
                    }
                }
                const auto mdia_box = wrap_box("mdia", mdia_body);
                const uint64_t mdia_hdr = mdia_box.size() - mdia_body.size();
                stco_rel_in_trak_body = trak_body.size() + mdia_hdr + stco_rel_in_mdia_body;
                trak_body.insert(trak_body.end(), mdia_box.begin(), mdia_box.end());
            } else {
                const auto b = strip_nested_box(tc);
                trak_body.insert(trak_body.end(), b.begin(), b.end());
            }
        }
        if (!found_stbl) return false;
        const auto trak_box = wrap_box("trak", trak_body);
        const uint64_t trak_hdr = trak_box.size() - trak_body.size();
        out_stco_entries_rel[ti] = moov_body.size() + trak_hdr + stco_rel_in_trak_body;
        moov_body.insert(moov_body.end(), trak_box.begin(), trak_box.end());
        ++ti;
    }

    out_moov = wrap_box("moov", moov_body);
    const uint64_t moov_hdr = out_moov.size() - moov_body.size();
    for (auto& off : out_stco_entries_rel) off += moov_hdr;
    return true;
}

bool clean_fmp4_file(std::ifstream& in, uint64_t file_size,
                     const std::vector<Box>& top, int moov_idx,
                     const std::vector<Box>& mdats,
                     const std::vector<uint8_t>& moov_orig,
                     const std::vector<Box>& moov_children,
                     const std::vector<TrackInfo>& tracks,
                     const std::filesystem::path& input,
                     const std::filesystem::path& output,
                     const Config& cfg, Messages& msg, Stats* out_stats) {
    const Box& moov_box = top[static_cast<std::size_t>(moov_idx)];
    uint32_t mvhd_timescale = 0;
    uint64_t mvhd_orig_dur = 0;
    std::unordered_map<uint32_t, TrexDefaults> trex_map;
    std::string err;

    bool found_mvhd = false;
    for (const auto& mc : moov_children) {
        if (mc.is("mvhd")) {
            if (!parse_mvhd_info(moov_orig.data(), moov_box.start, mc, mvhd_timescale, mvhd_orig_dur)) {
                msg.report(MessageLevel::warning, "invalid mvhd in fMP4, skipping: " + input.u8string());
                if (out_stats) out_stats->status = Status::skipped;
                return false;
            }
            found_mvhd = true;
        } else if (mc.is("mvex")) {
            if (!parse_trex_defaults(moov_orig.data(), moov_box.start, mc, trex_map, err)) {
                msg.report(MessageLevel::warning, "invalid mvex (" + err + "): " + input.u8string());
                if (out_stats) out_stats->status = Status::skipped;
                return false;
            }
        }
    }
    if (!found_mvhd || mvhd_timescale == 0u) {
        msg.report(MessageLevel::warning, "missing mvhd in fMP4: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }

    bool seen_first_moof = false;
    for (const auto& b : top) {
        if (b.is("emsg") || b.is("prft")) {
            msg.report(MessageLevel::warning, "fMP4 contains emsg/prft event/timing box, skipping: " + input.u8string());
            if (out_stats) out_stats->status = Status::skipped;
            return false;
        }
        if (b.is("moof")) {
            seen_first_moof = true;
            continue;
        }
        if (seen_first_moof && !b.is("mdat") && !b.is("mfra") && !b.is("sidx") && !b.is("styp") &&
            !is_removable_padding_stream(in, b)) {
            msg.report(MessageLevel::warning, "fMP4 contains non-fragment box after moof, skipping: " + input.u8string());
            if (out_stats) out_stats->status = Status::skipped;
            return false;
        }
    }

    for (const auto& tr : tracks) {
        if (tr.has_sdtp || tr.has_unsupported_sbgp || tr.has_subs || tr.has_stz2 || tr.sound_const_size_untrusted) {
            msg.report(MessageLevel::warning, "unsupported fMP4 sample table (sdtp/sbgp/subs/stz2/sound stsz mismatch), skipping: " + input.u8string());
            if (out_stats) out_stats->status = Status::skipped;
            return false;
        }
    }

    std::vector<DefragTrack> dtracks(tracks.size());
    if (!seed_initial_moov_samples(tracks, mdats, file_size, dtracks, err)) {
        msg.report(MessageLevel::warning, "cannot seed fMP4 moov samples (" + err + "): " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }

    uint64_t moof_count = 0;
    if (!parse_moof_fragments(in, top, mdats, file_size, tracks, trex_map, dtracks, moof_count, err)) {
        msg.report(MessageLevel::warning, "cannot defragment fMP4 (" + err + "): " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }

    for (std::size_t ti = 0; ti < tracks.size(); ++ti) {
        if (has_ambiguous_short_elst(tracks[ti], dtracks[ti], mvhd_timescale)) {
            msg.report(MessageLevel::warning, "fMP4 explicit edit list shorter than fragmented media, skipping: " + input.u8string());
            if (out_stats) out_stats->status = Status::skipped;
            return false;
        }
    }

    // flatten all chunks across tracks and check non-overlap
    std::vector<ChunkRef> all_chunks;
    uint64_t total_samples = 0;
    for (std::size_t ti = 0; ti < dtracks.size(); ++ti) {
        total_samples += dtracks[ti].samples.size();
        for (const auto& cr : dtracks[ti].chunks) all_chunks.push_back(cr);
    }
    if (total_samples == 0u) {
        msg.report(MessageLevel::warning, "fMP4 has zero samples, skipping: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }
    std::sort(all_chunks.begin(), all_chunks.end(), [](const ChunkRef& a, const ChunkRef& b) {
        if (a.orig_offset != b.orig_offset) return a.orig_offset < b.orig_offset;
        return a.orig_size < b.orig_size;
    });
    for (std::size_t i = 1; i < all_chunks.size(); ++i) {
        if (all_chunks[i].orig_offset < all_chunks[i - 1u].orig_offset + all_chunks[i - 1u].orig_size) {
            msg.report(MessageLevel::warning, "overlapping fMP4 chunks, skipping: " + input.u8string());
            if (out_stats) out_stats->status = Status::skipped;
            return false;
        }
    }

    // verify every unreferenced gap across fragment mdats before modifying anything
    std::vector<std::vector<std::size_t>> mdat_chunks(mdats.size());
    for (std::size_t aci = 0; aci < all_chunks.size(); ++aci) {
        mdat_chunks[all_chunks[aci].mdat_idx].push_back(aci);
    }

    struct MdatWriteItem {
        bool is_gap = false;
        uint64_t orig_offset = 0;
        uint64_t byte_len = 0;
        std::size_t chunk_list_idx = 0;
    };
    std::vector<MdatWriteItem> write_items;
    write_items.reserve(all_chunks.size() + mdats.size() * 2u);
    uint64_t mdat_gap_saved = 0;

    for (std::size_t mi = 0; mi < mdats.size(); ++mi) {
        const Box& mb = mdats[mi];
        if (mdat_chunks[mi].empty()) {
            if (!is_all_zero_stream(in, mb.payload_start(), mb.payload_size())) {
                msg.report(MessageLevel::warning, "fMP4 contains non-zero unreferenced mdat, skipping: " + input.u8string());
                if (out_stats) out_stats->status = Status::skipped;
                return false;
            }
            if (cfg.compact_mdat_gaps) {
                mdat_gap_saved += mb.payload_size();
            } else if (mb.payload_size() > 0u) {
                write_items.push_back({true, mb.payload_start(), mb.payload_size(), 0});
            }
            continue;
        }
        uint64_t pos = mb.payload_start();
        for (std::size_t aci : mdat_chunks[mi]) {
            const auto& cr = all_chunks[aci];
            if (cr.orig_offset > pos) {
                if (!is_removable_mdat_gap(in, pos, cr.orig_offset)) {
                    msg.report(MessageLevel::warning, "fMP4 contains non-zero unreferenced mdat gap, skipping: " + input.u8string());
                    if (out_stats) out_stats->status = Status::skipped;
                    return false;
                }
                const uint64_t glen = cr.orig_offset - pos;
                if (cfg.compact_mdat_gaps) mdat_gap_saved += glen;
                else write_items.push_back({true, pos, glen, 0});
            }
            write_items.push_back({false, cr.orig_offset, cr.orig_size, aci});
            pos = cr.orig_offset + cr.orig_size;
        }
        if (mb.end() > pos) {
            if (!is_removable_mdat_gap(in, pos, mb.end())) {
                msg.report(MessageLevel::warning, "fMP4 contains non-zero unreferenced mdat gap, skipping: " + input.u8string());
                if (out_stats) out_stats->status = Status::skipped;
                return false;
            }
            const uint64_t glen = mb.end() - pos;
            if (cfg.compact_mdat_gaps) mdat_gap_saved += glen;
            else write_items.push_back({true, pos, glen, 0});
        }
    }

    Stats st;
    st.status = Status::error;
    st.format = ContainerFormat::isobmff;
    st.input_bytes = file_size;
    st.mp4_fragments_merged = moof_count;
    st.mp4_mdat_gap_saved_bytes = mdat_gap_saved;

    // pass 1: clean eligible video tracks in bounded-memory parallel batches
    std::vector<VideoTrackPlan> vplans(tracks.size());
    std::vector<std::vector<uint32_t>> final_sizes(tracks.size());
    std::vector<std::vector<uint32_t>> orig_sizes(tracks.size());

    for (std::size_t ti = 0; ti < tracks.size(); ++ti) {
        const auto& tr = tracks[ti];
        const auto& dt = dtracks[ti];
        orig_sizes[ti].resize(dt.samples.size());
        for (std::size_t s = 0; s < dt.samples.size(); ++s) orig_sizes[ti][s] = dt.samples[s].orig_size;

        if (!tr.cleanable_video || dt.samples.empty()) {
            final_sizes[ti] = orig_sizes[ti];
            continue;
        }
        st.video_tracks++;
        std::vector<SampleLoc> locs(dt.samples.size());
        for (std::size_t s = 0; s < dt.samples.size(); ++s) {
            locs[s] = {dt.samples[s].orig_offset, dt.samples[s].orig_size};
        }
        if (!scan_video_track_pass1(in, tr.codec_cfg, locs, cfg, vplans[ti], st)) {
            msg.report(MessageLevel::error, "cannot read fMP4 video sample from " + input.u8string());
            if (out_stats) *out_stats = st;
            return false;
        }
        final_sizes[ti] = vplans[ti].new_sizes;
    }

    // update chunk new sizes and total merged mdat payload size
    for (auto& cr : all_chunks) {
        uint64_t nsz = 0;
        const auto& fsz = final_sizes[cr.track_idx];
        for (uint32_t k = 0; k < cr.sample_count; ++k) nsz += fsz[cr.first_sample + k];
        cr.new_size = nsz;
    }
    uint64_t mdat_payload_bytes = 0;
    for (auto& item : write_items) {
        if (!item.is_gap) item.byte_len = all_chunks[item.chunk_list_idx].new_size;
        mdat_payload_bytes += item.byte_len;
    }

    // decide which top-level non-fragment boxes to keep (ftyp + any non-frag/non-removable-pad boxes)
    std::vector<std::size_t> kept_top_pre;
    for (std::size_t i = 0; i < top.size(); ++i) {
        const Box& b = top[i];
        if (b.is("moov") || b.is("mdat") || b.is("moof") || b.is("mfra") ||
            b.is("sidx") || b.is("styp")) {
            continue;
        }
        if (cfg.strip_mp4_padding && is_removable_padding_stream(in, b)) {
            st.mp4_padding_saved_bytes += b.total_size;
            continue;
        }
        kept_top_pre.push_back(i);
    }
    // never expose an unrecognized leading box at byte 0
    if (!kept_top_pre.empty() && !is_valid_leading_box(top[kept_top_pre[0]])) {
        if (!top.empty() && is_removable_padding_stream(in, top[0]) && cfg.strip_mp4_padding) {
            st.mp4_padding_saved_bytes -= top[0].total_size;
            kept_top_pre.insert(kept_top_pre.begin(), 0);
        } else {
            msg.report(MessageLevel::warning, "unrecognized leading box in fMP4, skipping: " + input.u8string());
            st.status = Status::skipped;
            if (out_stats) *out_stats = st;
            return false;
        }
    }

    uint64_t pre_moov_bytes = 0;
    for (std::size_t idx : kept_top_pre) pre_moov_bytes += top[idx].total_size;

    const uint64_t mdat_hdr_size = (mdat_payload_bytes + 8ULL > std::numeric_limits<uint32_t>::max()) ? 16ULL : 8ULL;

    // build moov (try 32-bit stco first, promote to co64 if any chunk offset > UINT32_MAX)
    bool use_co64 = false;
    std::vector<uint8_t> moov_new;
    std::vector<uint64_t> stco_rels;
    for (int pass = 0; pass < 2; ++pass) {
        if (!rebuild_defrag_moov(moov_orig.data(), moov_box.start, moov_box,
                                 tracks, dtracks, final_sizes, mvhd_timescale,
                                 use_co64, cfg.strip_mp4_padding, moov_new, stco_rels)) {
            msg.report(MessageLevel::warning, "failed rebuilding defragmented moov: " + input.u8string());
            st.status = Status::skipped;
            if (out_stats) *out_stats = st;
            return false;
        }
        const uint64_t mdat_data_start = pre_moov_bytes + moov_new.size() + mdat_hdr_size;
        const uint64_t max_off = mdat_data_start + mdat_payload_bytes;
        if (!use_co64 && max_off > std::numeric_limits<uint32_t>::max()) {
            use_co64 = true;
            continue;
        }
        break;
    }

    const uint64_t mdat_data_start = pre_moov_bytes + moov_new.size() + mdat_hdr_size;
    const uint64_t out_total = mdat_data_start + mdat_payload_bytes;

    // compute final chunk offsets and patch stco/co64
    uint64_t cursor = mdat_data_start;
    for (const auto& item : write_items) {
        if (item.is_gap) {
            cursor += item.byte_len;
            continue;
        }
        auto& cr = all_chunks[item.chunk_list_idx];
        cr.new_offset = cursor;
        cursor += cr.new_size;
        const uint64_t stco_off = stco_rels[cr.track_idx];
        if (use_co64) {
            write_be64(moov_new.data() + stco_off + cr.chunk_idx * 8u, cr.new_offset);
        } else {
            write_be32(moov_new.data() + stco_off + cr.chunk_idx * 4u, static_cast<uint32_t>(cr.new_offset));
        }
    }

    if (out_total >= file_size) {
        st.status = Status::unchanged;
        st.output_bytes = file_size;
        st.mp4_fragments_merged = 0;
        st.mp4_padding_saved_bytes = 0;
        st.mp4_mdat_gap_saved_bytes = 0;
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

    TempFile tf;
    if (!tf.create(output, err)) {
        msg.report(MessageLevel::error, err + ": " + output.u8string());
        if (out_stats) *out_stats = st;
        return false;
    }

    std::vector<char> sbuf(kStreamBufBytes);
    for (std::size_t idx : kept_top_pre) {
        if (!stream_copy_range(in, tf, top[idx].start, top[idx].total_size, sbuf)) {
            msg.report(MessageLevel::error, "failed writing fMP4 header boxes: " + output.u8string());
            if (out_stats) *out_stats = st;
            return false;
        }
    }
    if (!tf.write(moov_new.data(), moov_new.size())) {
        msg.report(MessageLevel::error, "failed writing defragmented moov: " + output.u8string());
        if (out_stats) *out_stats = st;
        return false;
    }

    uint8_t mdat_hdr[16]{};
    static constexpr uint8_t kMdatTag[4] = {'m', 'd', 'a', 't'};
    if (mdat_hdr_size == 16u) {
        write_be32(mdat_hdr, 1u);
        std::memcpy(mdat_hdr + 4, kMdatTag, 4);
        write_be64(mdat_hdr + 8, mdat_payload_bytes + 16u);
    } else {
        write_be32(mdat_hdr, static_cast<uint32_t>(mdat_payload_bytes + 8u));
        std::memcpy(mdat_hdr + 4, kMdatTag, 4);
    }
    if (!tf.write(mdat_hdr, static_cast<std::size_t>(mdat_hdr_size))) {
        msg.report(MessageLevel::error, "failed writing defragmented mdat header: " + output.u8string());
        if (out_stats) *out_stats = st;
        return false;
    }

    for (const auto& item : write_items) {
        if (item.is_gap) {
            if (!stream_copy_range(in, tf, item.orig_offset, item.byte_len, sbuf)) {
                msg.report(MessageLevel::error, "failed copying fMP4 mdat gap: " + output.u8string());
                if (out_stats) *out_stats = st;
                return false;
            }
            continue;
        }
        const auto& cr = all_chunks[item.chunk_list_idx];
        const auto& tr = tracks[cr.track_idx];
        if (tr.cleanable_video && vplans[cr.track_idx].shrunk_any) {
            if (!stream_write_cleaned_chunk(in, tf, tr.codec_cfg, vplans[cr.track_idx],
                                            cr, orig_sizes[cr.track_idx], cfg, sbuf)) {
                msg.report(MessageLevel::error, "failed writing cleaned fMP4 chunk: " + output.u8string());
                if (out_stats) *out_stats = st;
                return false;
            }
        } else {
            if (!stream_copy_range(in, tf, cr.orig_offset, cr.orig_size, sbuf)) {
                msg.report(MessageLevel::error, "failed copying fMP4 chunk: " + output.u8string());
                if (out_stats) *out_stats = st;
                return false;
            }
        }
    }

    if (!tf.flush_and_close(err)) {
        msg.report(MessageLevel::error, err + ": " + output.u8string());
        if (out_stats) *out_stats = st;
        return false;
    }

    if (cfg.verify && !verify_isobmff_equal(input, tf.path(), msg)) {
        msg.report(MessageLevel::error, "internal verification failed after defragmenting " + input.u8string());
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
    st.output_bytes = out_total;
    if (out_stats) *out_stats = st;
    return true;
}

// ============================================================================
// Verification helpers
// ============================================================================

const char* find_unknown_offsets_file(std::ifstream& in,
                                      const std::vector<Box>& top,
                                      int moov_idx,
                                      const std::vector<uint8_t>& moov_buf,
                                      const std::vector<TrackInfo>& tracks,
                                      bool has_moof,
                                      bool& read_ok) {
    read_ok = true;
    std::vector<uint64_t> known_tables;
    known_tables.reserve(tracks.size());
    for (const auto& tr : tracks) {
        if (tr.stco_type_pos != 0u) known_tables.push_back(tr.stco_type_pos);
    }
    std::sort(known_tables.begin(), known_tables.end());

    const Box& moov_box = top[static_cast<std::size_t>(moov_idx)];
    if (const char* why = find_unknown_offsets_mem(moov_buf.data(), moov_buf.size(),
                                                   moov_box.start, moov_box.end(), known_tables)) {
        return why;
    }

    for (std::size_t i = 0; i < top.size(); ++i) {
        if (static_cast<int>(i) == moov_idx) continue;
        const Box& b = top[i];
        if (b.is("mdat")) continue;
        if (has_moof && (b.is("moof") || b.is("mfra") || b.is("sidx") || b.is("styp"))) continue;
        if (is_removable_padding_stream(in, b)) continue;
        if (const char* why = find_unknown_offsets_stream(in, b, read_ok)) return why;
        if (!read_ok) return nullptr;
    }
    return nullptr;
}

struct ParsedIso {
    std::ifstream in;
    uint64_t file_size = 0;
    std::vector<Box> top;
    Box moov_box;
    std::vector<uint8_t> moov_buf;
    std::vector<Box> moov_ch;
    std::vector<Box> mdats;
    std::vector<TrackInfo> tracks;
    std::vector<ChunkRef> chunks;
    uint32_t mvhd_timescale = 0;
    uint64_t mvhd_duration = 0;
    bool has_moof = false;
    bool has_cmov = false;
    bool has_unknown_offsets = false;
    SpecialBoxFlags special;
};

bool load_iso(const std::filesystem::path& p, ParsedIso& out) {
    out.in.open(p, std::ios::binary | std::ios::ate);
    if (!out.in) return false;
    const std::streampos ep = out.in.tellg();
    if (ep <= 0) return false;
    out.file_size = static_cast<uint64_t>(ep);
    out.in.seekg(0);

    std::string err;
    if (!parse_boxes_stream(out.in, 0, out.file_size, out.top, err)) return false;
    int moov_idx = -1;
    for (std::size_t i = 0; i < out.top.size(); ++i) {
        if (out.top[i].is("moof")) out.has_moof = true;
        else if (out.top[i].is("moov")) {
            if (moov_idx >= 0) return false;
            moov_idx = static_cast<int>(i);
        } else if (out.top[i].is("mdat")) {
            out.mdats.push_back(out.top[i]);
        } else {
            scan_top_box_special_stream(out.in, out.top[i], 0, out.special);
        }
    }
    if (moov_idx < 0 || out.top[static_cast<std::size_t>(moov_idx)].total_size > kMaxMoovBytes) return false;
    out.moov_box = out.top[static_cast<std::size_t>(moov_idx)];
    out.moov_buf.resize(static_cast<std::size_t>(out.moov_box.total_size));
    out.in.seekg(static_cast<std::streamoff>(out.moov_box.start));
    out.in.read(reinterpret_cast<char*>(out.moov_buf.data()),
                static_cast<std::streamsize>(out.moov_buf.size()));
    if (!out.in) return false;

    scan_special_boxes_mem(out.moov_buf.data(), out.moov_box.start, out.moov_box, 0, out.special);
    if (!parse_boxes_mem(out.moov_buf.data(), out.moov_box.start,
                         out.moov_box.payload_start(), out.moov_box.end(), out.moov_ch)) {
        return false;
    }
    for (const auto& c : out.moov_ch) {
        if (c.is("cmov") || c.is("rmra")) {
            out.has_cmov = true;
        } else if (c.is("mvhd")) {
            (void)parse_mvhd_info(out.moov_buf.data(), out.moov_box.start, c,
                                  out.mvhd_timescale, out.mvhd_duration);
        } else if (c.is("trak")) {
            TrackInfo tr;
            if (!parse_track(out.moov_buf.data(), out.moov_box.start, c, tr, err)) return false;
            if (tr.cleanable_video && (tr.const_sample_size > 0u || tr.has_stz2)) {
                tr.cleanable_video = false;
            }
            if (tr.encrypted || tr.has_saio) out.special.has_drm = true;
            out.tracks.push_back(std::move(tr));
        }
    }
    bool scan_ok = true;
    if (find_unknown_offsets_file(out.in, out.top, moov_idx, out.moov_buf, out.tracks, out.has_moof, scan_ok) != nullptr) {
        out.has_unknown_offsets = true;
    }
    if (!scan_ok) return false;
    if (!out.has_moof) {
        return build_track_chunks(out.tracks, out.mdats, out.file_size, out.chunks, err);
    }
    return true;
}

bool compare_track_samples_stream(std::ifstream& fa, std::ifstream& fb,
                                  const TrackInfo& ta,
                                  const std::vector<SampleLoc>& la,
                                  const std::vector<SampleLoc>& lb) {
    if (la.size() != lb.size()) return false;
    std::vector<uint8_t> sa_buf, sb_buf;
    std::vector<char> ba, bb;
    bool track_ps_modified = false;

    for (std::size_t s = 0; s < la.size(); ++s) {
        const uint32_t sza = la[s].size;
        const uint32_t szb = lb[s].size;
        if (!ta.cleanable_video) {
            if (sza != szb) return false;
            if (sza == 0u) continue;
            if (sza <= kStreamBufBytes) {
                sa_buf.resize(sza);
                sb_buf.resize(szb);
                fa.seekg(static_cast<std::streamoff>(la[s].offset));
                fb.seekg(static_cast<std::streamoff>(lb[s].offset));
                fa.read(reinterpret_cast<char*>(sa_buf.data()), static_cast<std::streamsize>(sza));
                fb.read(reinterpret_cast<char*>(sb_buf.data()), static_cast<std::streamsize>(szb));
                if (!fa || !fb || std::memcmp(sa_buf.data(), sb_buf.data(), sza) != 0) return false;
            } else {
                if (ba.empty()) { ba.resize(kStreamBufBytes); bb.resize(kStreamBufBytes); }
                if (!stream_compare_range(fa, la[s].offset, fb, lb[s].offset, sza, ba, bb)) return false;
            }
            continue;
        }

        if (sza > kMaxCleanSampleBytes || szb > kMaxCleanSampleBytes) {
            if (sza != szb) return false;
            if (ba.empty()) { ba.resize(kStreamBufBytes); bb.resize(kStreamBufBytes); }
            if (!stream_compare_range(fa, la[s].offset, fb, lb[s].offset, sza, ba, bb)) return false;
            track_ps_modified = true;
            continue;
        }

        sa_buf.resize(sza);
        sb_buf.resize(szb);
        if (sza > 0u) {
            fa.seekg(static_cast<std::streamoff>(la[s].offset));
            fa.read(reinterpret_cast<char*>(sa_buf.data()), static_cast<std::streamsize>(sza));
        }
        if (szb > 0u) {
            fb.seekg(static_cast<std::streamoff>(lb[s].offset));
            fb.read(reinterpret_cast<char*>(sb_buf.data()), static_cast<std::streamsize>(szb));
        }
        if (!fa || !fb) return false;

        const bool allow_dup = ta.codec_cfg.allow_dup_param_strip && !track_ps_modified;
        if (!verify_sample_equal(sa_buf.data(), sza, sb_buf.data(), szb,
                                 ta.codec_cfg.codec, ta.codec_cfg.nal_length_size,
                                 ta.codec_cfg.param_sets, allow_dup, true, true)) {
            return false;
        }
        if (!track_ps_modified &&
            sample_has_non_config_param_set(sa_buf.data(), sza, ta.codec_cfg.codec,
                                            ta.codec_cfg.nal_length_size, ta.codec_cfg.param_sets)) {
            track_ps_modified = true;
        }
    }
    return true;
}

bool verify_defrag_equal(ParsedIso& pa, ParsedIso& pb) {
    if (pa.special.has_iloc || pb.special.has_iloc || pa.special.has_drm || pb.special.has_drm ||
        pa.special.has_c2pa || pb.special.has_c2pa || pa.special.has_gps || pb.special.has_gps ||
        pa.has_cmov || pb.has_cmov || pa.has_unknown_offsets || pb.has_unknown_offsets) {
        return false;
    }
    if (pa.tracks.size() != pb.tracks.size()) return false;
    for (const auto& tr : pa.tracks) {
        if (tr.is_hint || tr.external_dref || tr.has_subs || tr.has_stz2 ||
            tr.has_sdtp || tr.has_unsupported_sbgp || tr.sound_const_size_untrusted) {
            return false;
        }
    }
    for (const auto& tr : pb.tracks) {
        if (tr.is_hint || tr.external_dref || tr.has_subs || tr.has_stz2 ||
            tr.has_unsupported_sbgp || tr.sound_const_size_untrusted) {
            return false;
        }
    }

    bool seen_first_moof = false;
    for (const auto& x : pa.top) {
        if (x.is("emsg") || x.is("prft")) return false;
        if (x.is("moof")) { seen_first_moof = true; continue; }
        if (seen_first_moof && !x.is("mdat") && !x.is("mfra") && !x.is("sidx") && !x.is("styp") &&
            !is_removable_padding_stream(pa.in, x)) {
            return false;
        }
    }

    // verify non-fragment, non-removable-padding top-level boxes (ftyp, metadata, non-zero free/skip) match
    std::vector<std::size_t> top_a, top_b;
    for (std::size_t i = 0; i < pa.top.size(); ++i) {
        const Box& x = pa.top[i];
        if (x.is("moov") || x.is("mdat") || x.is("moof") ||
            x.is("mfra") || x.is("sidx") || x.is("styp") ||
            is_removable_padding_stream(pa.in, x)) {
            continue;
        }
        top_a.push_back(i);
    }
    for (std::size_t i = 0; i < pb.top.size(); ++i) {
        const Box& x = pb.top[i];
        if (x.is("moov") || x.is("mdat") || is_removable_padding_stream(pb.in, x)) continue;
        top_b.push_back(i);
    }
    if (top_a.size() != top_b.size()) return false;
    std::vector<char> ba(kStreamBufBytes), bb(kStreamBufBytes);
    for (std::size_t i = 0; i < top_a.size(); ++i) {
        const Box& xa = pa.top[top_a[i]];
        const Box& xb = pb.top[top_b[i]];
        if (std::memcmp(xa.fourcc, xb.fourcc, 4) != 0 || xa.payload_size() != xb.payload_size()) {
            return false;
        }
        if (!stream_compare_range(pa.in, xa.payload_start(), pb.in, xb.payload_start(),
                                  xa.payload_size(), ba, bb)) {
            return false;
        }
    }

    // parse full logical timeline of fragmented file a and defragmented file b
    std::unordered_map<uint32_t, TrexDefaults> trex_map;
    std::string err;
    for (const auto& mc : pa.moov_ch) {
        if (mc.is("mvex")) {
            if (!parse_trex_defaults(pa.moov_buf.data(), pa.moov_box.start, mc, trex_map, err)) {
                return false;
            }
        }
    }
    std::vector<DefragTrack> dta(pa.tracks.size());
    std::vector<DefragTrack> dtb(pb.tracks.size());
    if (!seed_initial_moov_samples(pa.tracks, pa.mdats, pa.file_size, dta, err)) return false;
    uint64_t moof_cnt = 0;
    if (!parse_moof_fragments(pa.in, pa.top, pa.mdats, pa.file_size, pa.tracks, trex_map, dta, moof_cnt, err)) {
        return false;
    }
    if (!seed_initial_moov_samples(pb.tracks, pb.mdats, pb.file_size, dtb, err)) return false;

    for (std::size_t ti = 0; ti < pa.tracks.size(); ++ti) {
        if (has_ambiguous_short_elst(pa.tracks[ti], dta[ti], pa.mvhd_timescale)) return false;
    }

    // verify unreferenced mdat ranges in pa vs pb (never allow non-zero gaps to disappear)
    std::vector<ChunkRef> chunks_a;
    for (const auto& dt : dta) {
        for (const auto& cr : dt.chunks) chunks_a.push_back(cr);
    }
    std::sort(chunks_a.begin(), chunks_a.end(), [](const ChunkRef& x, const ChunkRef& y) {
        if (x.orig_offset != y.orig_offset) return x.orig_offset < y.orig_offset;
        return x.orig_size < y.orig_size;
    });
    std::vector<std::vector<std::size_t>> mca(pa.mdats.size());
    for (std::size_t i = 0; i < chunks_a.size(); ++i) mca[chunks_a[i].mdat_idx].push_back(i);

    struct GapRange {
        uint64_t start = 0;
        uint64_t len = 0;
        bool is_orphan_mdat = false;
    };
    std::vector<std::vector<GapRange>> pa_slot_gaps(chunks_a.size() + 1u);
    std::size_t next_chunk_slot = 0;
    for (std::size_t mi = 0; mi < pa.mdats.size(); ++mi) {
        const Box& mb = pa.mdats[mi];
        if (mca[mi].empty()) {
            if (mb.payload_size() > 0u) {
                pa_slot_gaps[next_chunk_slot].push_back({mb.payload_start(), mb.payload_size(), true});
            }
            continue;
        }
        uint64_t pos = mb.payload_start();
        for (std::size_t aci : mca[mi]) {
            const auto& cr = chunks_a[aci];
            if (cr.orig_offset > pos) {
                pa_slot_gaps[aci].push_back({pos, cr.orig_offset - pos, false});
            }
            pos = cr.orig_offset + cr.orig_size;
            next_chunk_slot = aci + 1u;
        }
        if (mb.end() > pos) {
            pa_slot_gaps[next_chunk_slot].push_back({pos, mb.end() - pos, false});
        }
    }

    uint64_t pb_mdat_total = 0;
    for (const auto& m : pb.mdats) pb_mdat_total += m.payload_size();
    uint64_t pb_used = 0;
    for (const auto& c : pb.chunks) pb_used += c.orig_size;
    const uint64_t pb_gap_total = (pb_mdat_total > pb_used) ? (pb_mdat_total - pb_used) : 0u;

    if (pb_gap_total == 0u) {
        for (const auto& slot : pa_slot_gaps) {
            for (const auto& g : slot) {
                if (g.is_orphan_mdat) {
                    if (!is_all_zero_stream(pa.in, g.start, g.len)) return false;
                } else {
                    if (!is_removable_mdat_gap(pa.in, g.start, g.start + g.len)) return false;
                }
            }
        }
    } else {
        if (pb.mdats.size() != 1u || pb.chunks.size() != chunks_a.size()) return false;
        uint64_t pos_b = pb.mdats[0].payload_start();
        for (std::size_t slot = 0; slot <= chunks_a.size(); ++slot) {
            const uint64_t end_b = (slot < chunks_a.size()) ? pb.chunks[slot].orig_offset : pb.mdats[0].end();
            if (slot < chunks_a.size()) {
                if (chunks_a[slot].track_idx != pb.chunks[slot].track_idx ||
                    chunks_a[slot].chunk_idx != pb.chunks[slot].chunk_idx) {
                    return false;
                }
            }
            const uint64_t gb = end_b - pos_b;
            uint64_t ga = 0;
            for (const auto& g : pa_slot_gaps[slot]) ga += g.len;
            if (gb == 0u) {
                for (const auto& g : pa_slot_gaps[slot]) {
                    if (g.is_orphan_mdat) {
                        if (!is_all_zero_stream(pa.in, g.start, g.len)) return false;
                    } else {
                        if (!is_removable_mdat_gap(pa.in, g.start, g.start + g.len)) return false;
                    }
                }
            } else {
                if (gb != ga) return false;
                uint64_t cur_b = pos_b;
                for (const auto& g : pa_slot_gaps[slot]) {
                    if (!stream_compare_range(pa.in, g.start, pb.in, cur_b, g.len, ba, bb)) return false;
                    cur_b += g.len;
                }
            }
            if (slot < chunks_a.size()) pos_b = pb.chunks[slot].orig_offset + pb.chunks[slot].orig_size;
        }
    }

    // verify moov non-trak/non-mvex/non-mvhd/non-padding boxes match
    auto strip_child = [](const ParsedIso& pi, const Box& b) -> std::vector<uint8_t> {
        MoovStripPlan plan;
        std::vector<Box> anc = {b};
        collect_moov_padding(pi.moov_buf.data(), pi.moov_box.start, b, b.payload_start(), anc, plan, 0);
        if (b.is("meta") && b.payload_size() >= 12u) {
            const uint8_t* mp = pi.moov_buf.data() + (b.payload_start() - pi.moov_box.start);
            std::vector<Box> probe;
            if (read_be32(mp) == 0u &&
                parse_boxes_mem(pi.moov_buf.data(), pi.moov_box.start, b.payload_start() + 4u, b.end(), probe)) {
                plan = {};
                anc = {b};
                collect_moov_padding(pi.moov_buf.data(), pi.moov_box.start, b, b.payload_start() + 4u, anc, plan, 0);
            }
        }
        plan.finalize();
        const uint64_t brel = b.start - pi.moov_box.start;
        std::vector<uint8_t> res;
        uint64_t cur = brel;
        for (const auto& [rstart, rlen] : plan.removed) {
            if (rstart > cur) res.insert(res.end(), pi.moov_buf.data() + cur, pi.moov_buf.data() + rstart);
            cur = rstart + rlen;
        }
        if (cur < brel + b.total_size) {
            res.insert(res.end(), pi.moov_buf.data() + cur, pi.moov_buf.data() + brel + b.total_size);
        }
        for (const auto& [rel, dec] : plan.dec_by_rel) {
            const Box& bx = plan.box_by_rel.at(rel);
            if (!bx.explicit_size) continue;
            const uint64_t npos = plan.shift(rel) - plan.shift(brel);
            const uint64_t nsz = bx.total_size - dec;
            if (bx.header_size == 16u) write_be64(res.data() + npos + 8u, nsz);
            else write_be32(res.data() + npos, static_cast<uint32_t>(nsz));
        }
        return res;
    };

    std::vector<Box> extra_a, extra_b;
    for (const auto& c : pa.moov_ch) {
        if (!is_removable_padding_mem(pa.moov_buf.data(), pa.moov_box.start, c) &&
            !c.is("trak") && !c.is("mvex") && !c.is("mvhd")) {
            extra_a.push_back(c);
        }
    }
    for (const auto& c : pb.moov_ch) {
        if (!is_removable_padding_mem(pb.moov_buf.data(), pb.moov_box.start, c) &&
            !c.is("trak") && !c.is("mvex") && !c.is("mvhd")) {
            extra_b.push_back(c);
        }
    }
    if (extra_a.size() != extra_b.size()) return false;
    for (std::size_t i = 0; i < extra_a.size(); ++i) {
        if (strip_child(pa, extra_a[i]) != strip_child(pb, extra_b[i])) return false;
    }

    if (pa.mvhd_timescale != pb.mvhd_timescale || pa.mvhd_timescale == 0u) return false;

    uint64_t exp_max_tkhd_dur = 0;
    for (std::size_t ti = 0; ti < pa.tracks.size(); ++ti) {
        const auto& ta = pa.tracks[ti];
        const auto& tb = pb.tracks[ti];
        if (ta.track_id != tb.track_id ||
            std::memcmp(ta.handler, tb.handler, 4) != 0 ||
            ta.media_timescale != tb.media_timescale ||
            ta.cleanable_video != tb.cleanable_video ||
            ta.codec_cfg.codec != tb.codec_cfg.codec) {
            return false;
        }

        // verify resolved elst and durations match
        std::vector<ElstEntry> exp_elst;
        uint64_t exp_tkhd_dur = 0;
        if (!compute_resolved_elst(ta, dta[ti], pa.mvhd_timescale, exp_elst, exp_tkhd_dur)) return false;
        if (tb.mdhd_duration != track_media_duration(dta[ti]) || tb.tkhd_duration != exp_tkhd_dur) return false;
        if (exp_tkhd_dur > exp_max_tkhd_dur) exp_max_tkhd_dur = exp_tkhd_dur;
        if (ta.has_elst != tb.has_elst) return false;
        if (ta.has_elst) {
            if (exp_elst.size() != tb.elst.size()) return false;
            for (std::size_t i = 0; i < exp_elst.size(); ++i) {
                if (exp_elst[i].segment_duration != tb.elst[i].segment_duration ||
                    exp_elst[i].media_time != tb.elst[i].media_time ||
                    exp_elst[i].media_rate != tb.elst[i].media_rate) {
                    return false;
                }
            }
        }

        // verify stsd and optional roll sgpd byte-for-byte
        auto get_stbl_box = [](const ParsedIso& pi, const Box& trak, const char (&tag)[5]) -> std::vector<uint8_t> {
            std::vector<Box> tc, mc, mnc, sc;
            if (!parse_boxes_mem(pi.moov_buf.data(), pi.moov_box.start, trak.payload_start(), trak.end(), tc)) return {};
            for (const auto& t : tc) {
                if (!t.is("mdia")) continue;
                if (!parse_boxes_mem(pi.moov_buf.data(), pi.moov_box.start, t.payload_start(), t.end(), mc)) return {};
                for (const auto& m : mc) {
                    if (!m.is("minf")) continue;
                    if (!parse_boxes_mem(pi.moov_buf.data(), pi.moov_box.start, m.payload_start(), m.end(), mnc)) return {};
                    for (const auto& mn : mnc) {
                        if (!mn.is("stbl")) continue;
                        if (!parse_boxes_mem(pi.moov_buf.data(), pi.moov_box.start, mn.payload_start(), mn.end(), sc)) return {};
                        for (const auto& s : sc) {
                            if (s.is(tag)) {
                                const uint8_t* p = pi.moov_buf.data() + (s.start - pi.moov_box.start);
                                return std::vector<uint8_t>(p, p + s.total_size);
                            }
                        }
                    }
                }
            }
            return {};
        };
        const auto stsd_a = get_stbl_box(pa, ta.trak_box, "stsd");
        const auto stsd_b = get_stbl_box(pb, tb.trak_box, "stsd");
        if (stsd_a.empty() || stsd_a != stsd_b) return false;
        if (ta.has_roll_sbgp != tb.has_roll_sbgp || ta.has_roll_sgpd != tb.has_roll_sgpd) return false;
        if (ta.has_roll_sbgp) {
            if (tb.roll_sbgp_group_idx != ta.roll_sbgp_group_idx ||
                tb.roll_sbgp_sample_count != dta[ti].samples.size()) {
                return false;
            }
            const auto sgpd_a = get_stbl_box(pa, ta.trak_box, "sgpd");
            const auto sgpd_b = get_stbl_box(pb, tb.trak_box, "sgpd");
            if (sgpd_a.empty() || sgpd_a != sgpd_b) return false;
        }

        // verify sample timeline, sdtp dependency flags, and payloads
        const auto& sa = dta[ti].samples;
        const auto& sb = dtb[ti].samples;
        if (sa.size() != sb.size()) return false;
        if (dta[ti].need_sdtp) {
            if (!tb.has_sdtp || tb.sdtp.size() != sa.size()) return false;
            for (std::size_t s = 0; s < sa.size(); ++s) {
                if (tb.sdtp[s] != sa[s].sdtp_byte) return false;
            }
        } else if (tb.has_sdtp) {
            return false;
        }
        std::vector<SampleLoc> la(sa.size()), lb(sb.size());
        for (std::size_t s = 0; s < sa.size(); ++s) {
            if (sa[s].dts != sb[s].dts ||
                sa[s].cts != sb[s].cts ||
                sa[s].duration != sb[s].duration ||
                sa[s].is_sync != sb[s].is_sync) {
                return false;
            }
            la[s] = {sa[s].orig_offset, sa[s].orig_size};
            lb[s] = {sb[s].orig_offset, sb[s].orig_size};
        }
        if (!compare_track_samples_stream(pa.in, pb.in, ta, la, lb)) return false;
    }
    return pb.mvhd_duration == exp_max_tkhd_dur;
}

} // namespace

bool is_isobmff_file(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    uint8_t hdr[12]{};
    in.read(reinterpret_cast<char*>(hdr), 12);
    if (in.gcount() < 12) return false;
    const uint32_t sz = read_be32(hdr);
    if (sz != 1u && sz < 8u) return false;
    return std::memcmp(hdr + 4, "ftyp", 4) == 0 ||
           std::memcmp(hdr + 4, "moov", 4) == 0 ||
           std::memcmp(hdr + 4, "mdat", 4) == 0 ||
           std::memcmp(hdr + 4, "wide", 4) == 0 ||
           std::memcmp(hdr + 4, "free", 4) == 0;
}

bool clean_isobmff_file(const std::filesystem::path& input,
                        const std::filesystem::path& output,
                        const Config& cfg,
                        Messages& msg,
                        Stats* out_stats) {
    std::ifstream in(input, std::ios::binary | std::ios::ate);
    if (!in) {
        msg.report(MessageLevel::error, "cannot open " + input.u8string());
        return false;
    }
    const std::streampos end_pos = in.tellg();
    if (end_pos <= 0) {
        msg.report(MessageLevel::warning, "empty file: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }
    const uint64_t file_size = static_cast<uint64_t>(end_pos);
    in.seekg(0);

    std::vector<Box> top;
    std::string err;
    if (!parse_boxes_stream(in, 0, file_size, top, err)) {
        msg.report(MessageLevel::warning, "damaged ISOBMFF (" + err + "): " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }

    int moov_idx = -1;
    std::vector<Box> mdats;
    std::vector<std::size_t> mdat_top_indices;
    bool has_moof = false;
    bool has_mfra = false;
    SpecialBoxFlags special;

    for (std::size_t i = 0; i < top.size(); ++i) {
        if (top[i].is("moof")) has_moof = true;
        else if (top[i].is("mfra")) has_mfra = true;
        else if (top[i].is("moov")) {
            if (moov_idx >= 0) {
                msg.report(MessageLevel::warning, "multiple moov boxes, skipping: " + input.u8string());
                if (out_stats) out_stats->status = Status::skipped;
                return false;
            }
            moov_idx = static_cast<int>(i);
        } else if (top[i].is("mdat")) {
            mdats.push_back(top[i]);
            mdat_top_indices.push_back(i);
        } else {
            scan_top_box_special_stream(in, top[i], 0, special);
        }
    }

    if (special.has_iloc) {
        msg.report(MessageLevel::warning, "ISOBMFF contains iloc item offsets, skipping: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }
    if (special.has_drm) {
        msg.report(MessageLevel::warning, "ISOBMFF contains DRM/encrypted boxes, skipping: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }
    if (special.has_c2pa) {
        msg.report(MessageLevel::warning, "ISOBMFF contains C2PA content credentials manifest, skipping: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }
    if (special.has_gps) {
        msg.report(MessageLevel::warning, "ISOBMFF contains camera GPS absolute-offset index box, skipping: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }
    if (has_mfra && !has_moof) {
        msg.report(MessageLevel::warning, "unexpected mfra without moof, skipping: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }
    if (moov_idx < 0) {
        msg.report(MessageLevel::warning, "missing moov box: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }
    if (has_moof && !cfg.defragment_mp4) {
        msg.report(MessageLevel::warning, "fragmented ISOBMFF (moof) with defragmentation disabled: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }

    const Box& moov_box = top[static_cast<std::size_t>(moov_idx)];
    if (moov_box.total_size > kMaxMoovBytes) {
        msg.report(MessageLevel::warning, "moov box too large, skipping: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }

    std::vector<uint8_t> moov_orig(static_cast<std::size_t>(moov_box.total_size));
    in.seekg(static_cast<std::streamoff>(moov_box.start));
    in.read(reinterpret_cast<char*>(moov_orig.data()), static_cast<std::streamsize>(moov_orig.size()));
    if (!in) {
        msg.report(MessageLevel::error, "cannot read moov from " + input.u8string());
        return false;
    }

    scan_special_boxes_mem(moov_orig.data(), moov_box.start, moov_box, 0, special);
    if (special.has_iloc) {
        msg.report(MessageLevel::warning, "ISOBMFF contains iloc item offsets, skipping: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }
    if (special.has_drm) {
        msg.report(MessageLevel::warning, "ISOBMFF contains DRM/encrypted boxes, skipping: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }
    if (special.has_c2pa) {
        msg.report(MessageLevel::warning, "ISOBMFF contains C2PA content credentials manifest, skipping: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }
    if (special.has_gps) {
        msg.report(MessageLevel::warning, "ISOBMFF contains camera GPS absolute-offset index box, skipping: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }

    std::vector<Box> moov_children;
    if (!parse_boxes_mem(moov_orig.data(), moov_box.start, moov_box.payload_start(), moov_box.end(), moov_children)) {
        msg.report(MessageLevel::warning, "malformed moov box: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }

    for (const auto& mc : moov_children) {
        if (mc.is("cmov") || mc.is("rmra")) {
            msg.report(MessageLevel::warning, "QuickTime compressed/reference moov (cmov/rmra), skipping: " + input.u8string());
            if (out_stats) out_stats->status = Status::skipped;
            return false;
        }
    }

    std::vector<TrackInfo> tracks;
    bool any_untrusted_sound_const_size = false;
    uint64_t total_moov_samples = 0;
    for (const auto& mc : moov_children) {
        if (!mc.is("trak")) continue;
        TrackInfo tr;
        if (!parse_track(moov_orig.data(), moov_box.start, mc, tr, err)) {
            msg.report(MessageLevel::warning, "damaged track (" + err + "): " + input.u8string());
            if (out_stats) out_stats->status = Status::skipped;
            return false;
        }
        if (tr.external_dref || tr.has_saio || tr.encrypted || tr.is_hint || tr.has_subs) {
            msg.report(MessageLevel::warning, "unsupported track feature (external dref/DRM/hint/subs), skipping: " + input.u8string());
            if (out_stats) out_stats->status = Status::skipped;
            return false;
        }
        if (tr.cleanable_video && (tr.const_sample_size > 0u || tr.has_stz2)) {
            tr.cleanable_video = false;
        }
        if (tr.sound_const_size_untrusted) any_untrusted_sound_const_size = true;
        total_moov_samples += tr.sample_count;
        tracks.push_back(std::move(tr));
    }

    bool scan_ok = true;
    if (const char* why = find_unknown_offsets_file(in, top, moov_idx, moov_orig, tracks, has_moof, scan_ok)) {
        msg.report(MessageLevel::warning,
                   std::string("ISOBMFF contains ") + why + ", skipping: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }
    if (!scan_ok) {
        msg.report(MessageLevel::error, "cannot read ISOBMFF boxes from " + input.u8string());
        return false;
    }

    if (has_moof) {
        return clean_fmp4_file(in, file_size, top, moov_idx, mdats, moov_orig, moov_children,
                               tracks, input, output, cfg, msg, out_stats);
    }

    if (tracks.empty() || total_moov_samples == 0u) {
        msg.report(MessageLevel::warning, "ISOBMFF has no readable media samples, skipping: " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }

    std::vector<ChunkRef> chunks;
    if (!build_track_chunks(tracks, mdats, file_size, chunks, err)) {
        msg.report(MessageLevel::warning, "unsupported ISOBMFF layout (" + err + "): " + input.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        return false;
    }

    const bool effective_compact_mdat = cfg.compact_mdat_gaps && !any_untrusted_sound_const_size;

    // plan padding stripping inside moov and at top level (empty or all-zero boxes only)
    MoovStripPlan moov_plan;
    uint64_t mp4_pad_bytes = 0;
    std::vector<uint8_t> strip_top(top.size(), 0);
    if (cfg.strip_mp4_padding) {
        std::vector<Box> ancestors = {moov_box};
        collect_moov_padding(moov_orig.data(), moov_box.start, moov_box, moov_box.payload_start(),
                             ancestors, moov_plan, 0);
        moov_plan.finalize();
        for (const auto& [_, len] : moov_plan.removed) mp4_pad_bytes += len;
        for (std::size_t i = 0; i < top.size(); ++i) {
            if (is_removable_padding_stream(in, top[i])) strip_top[i] = 1;
        }
    }

    // group chunks by mdat (preserving ascending orig_offset)
    std::vector<std::vector<std::size_t>> mdat_chunks(mdats.size());
    for (std::size_t ci = 0; ci < chunks.size(); ++ci) {
        mdat_chunks[chunks[ci].mdat_idx].push_back(ci);
    }

    // optionally strip completely unreferenced orphan mdat boxes only if payload is empty or all-zero
    uint64_t mdat_gap_saved = 0;
    if (effective_compact_mdat) {
        for (std::size_t mi = 0; mi < mdats.size(); ++mi) {
            if (mdat_chunks[mi].empty() &&
                is_all_zero_stream(in, mdats[mi].payload_start(), mdats[mi].payload_size())) {
                strip_top[mdat_top_indices[mi]] = 1;
            }
        }
    }

    // never strip top[0] if doing so would expose an unrecognized leading box type
    if (!top.empty() && strip_top[0]) {
        std::size_t first_kept = 0;
        while (first_kept < top.size() && strip_top[first_kept]) ++first_kept;
        if (first_kept >= top.size() || !is_valid_leading_box(top[first_kept])) {
            strip_top[0] = 0;
        }
    }

    // count top-level stripped padding vs stripped orphan mdats
    std::vector<int> top_to_mdat(top.size(), -1);
    for (std::size_t mi = 0; mi < mdat_top_indices.size(); ++mi) {
        top_to_mdat[mdat_top_indices[mi]] = static_cast<int>(mi);
    }
    for (std::size_t i = 0; i < top.size(); ++i) {
        if (!strip_top[i]) continue;
        if (top_to_mdat[i] >= 0) mdat_gap_saved += top[i].total_size;
        else mp4_pad_bytes += top[i].total_size;
    }

    Stats st;
    st.status = Status::error;
    st.format = ContainerFormat::isobmff;
    st.input_bytes = file_size;
    st.mp4_padding_saved_bytes = mp4_pad_bytes;

    // pass 1: scan all eligible video tracks in bounded-memory parallel batches
    std::vector<VideoTrackPlan> vplans(tracks.size());
    for (std::size_t ti = 0; ti < tracks.size(); ++ti) {
        const auto& tr = tracks[ti];
        if (!tr.cleanable_video || tr.sample_count == 0u) continue;
        st.video_tracks++;

        std::vector<SampleLoc> locs(tr.sample_count);
        for (const auto& cr : chunks) {
            if (cr.track_idx != ti) continue;
            uint64_t off = cr.orig_offset;
            for (uint32_t k = 0; k < cr.sample_count; ++k) {
                const uint32_t sidx = cr.first_sample + k;
                const uint32_t ssz = tr.sample_sizes[sidx];
                locs[sidx] = {off, ssz};
                off += ssz;
            }
        }
        if (!scan_video_track_pass1(in, tr.codec_cfg, locs, cfg, vplans[ti], st)) {
            msg.report(MessageLevel::error, "cannot read video sample from " + input.u8string());
            if (out_stats) *out_stats = st;
            return false;
        }
    }

    // update chunk sizes and compute per-mdat saved bytes (per-gap zero/stale-moov check)
    std::vector<uint64_t> mdat_sample_saved(mdats.size(), 0);
    for (auto& cr : chunks) {
        if (!tracks[cr.track_idx].cleanable_video) continue;
        uint64_t nsz = 0;
        const auto& nsizes = vplans[cr.track_idx].new_sizes;
        for (uint32_t k = 0; k < cr.sample_count; ++k) nsz += nsizes[cr.first_sample + k];
        cr.new_size = nsz;
        mdat_sample_saved[cr.mdat_idx] += (cr.orig_size - nsz);
    }

    std::vector<uint64_t> mdat_gap_by_idx(mdats.size(), 0);
    std::vector<std::vector<uint8_t>> mdat_drop_gap(mdats.size());
    for (std::size_t mi = 0; mi < mdats.size(); ++mi) {
        if (strip_top[mdat_top_indices[mi]]) continue;
        const std::size_t n_slots = mdat_chunks[mi].size() + 1u;
        mdat_drop_gap[mi].assign(n_slots, 0u);
        if (!effective_compact_mdat) continue;
        uint64_t pos = mdats[mi].payload_start();
        for (std::size_t k = 0; k < mdat_chunks[mi].size(); ++k) {
            const auto& cr = chunks[mdat_chunks[mi][k]];
            if (cr.orig_offset > pos && is_removable_mdat_gap(in, pos, cr.orig_offset)) {
                mdat_drop_gap[mi][k] = 1u;
                mdat_gap_by_idx[mi] += (cr.orig_offset - pos);
            }
            pos = cr.orig_offset + cr.orig_size;
        }
        if (mdats[mi].end() > pos && is_removable_mdat_gap(in, pos, mdats[mi].end())) {
            mdat_drop_gap[mi][mdat_chunks[mi].size()] = 1u;
            mdat_gap_by_idx[mi] += (mdats[mi].end() - pos);
        }
        mdat_gap_saved += mdat_gap_by_idx[mi];
    }
    st.mp4_mdat_gap_saved_bytes = mdat_gap_saved;

    uint64_t total_mdat_saved = mdat_gap_saved;
    for (uint64_t s : mdat_sample_saved) total_mdat_saved += s;

    if (total_mdat_saved == 0u && mp4_pad_bytes == 0u) {
        st.status = Status::unchanged;
        st.output_bytes = file_size;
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

    // build new moov buffer with stripped padding and updated container sizes
    std::vector<uint8_t> moov_new;
    moov_new.reserve(moov_orig.size());
    {
        uint64_t cur = 0;
        for (const auto& [rstart, rlen] : moov_plan.removed) {
            if (rstart > cur) {
                moov_new.insert(moov_new.end(),
                                moov_orig.begin() + static_cast<std::ptrdiff_t>(cur),
                                moov_orig.begin() + static_cast<std::ptrdiff_t>(rstart));
            }
            cur = rstart + rlen;
        }
        if (cur < moov_orig.size()) {
            moov_new.insert(moov_new.end(),
                            moov_orig.begin() + static_cast<std::ptrdiff_t>(cur),
                            moov_orig.end());
        }
        for (const auto& [rel, dec] : moov_plan.dec_by_rel) {
            const Box& b = moov_plan.box_by_rel.at(rel);
            if (!b.explicit_size) continue;
            const uint64_t new_pos = moov_plan.shift(rel);
            const uint64_t new_sz = b.total_size - dec;
            if (b.header_size == 16u) write_be64(moov_new.data() + new_pos + 8u, new_sz);
            else write_be32(moov_new.data() + new_pos, static_cast<uint32_t>(new_sz));
        }
    }

    // compute exact new file offsets for all kept top-level boxes and chunks
    std::vector<uint64_t> mdat_new_payload_start(mdats.size(), 0);
    std::vector<uint64_t> mdat_new_total(mdats.size(), 0);
    uint64_t out_cursor = 0;
    for (std::size_t i = 0; i < top.size(); ++i) {
        if (strip_top[i]) continue;
        if (static_cast<int>(i) == moov_idx) {
            out_cursor += moov_new.size();
        } else if (top_to_mdat[i] >= 0) {
            const std::size_t mi = static_cast<std::size_t>(top_to_mdat[i]);
            const uint64_t new_tot = mdats[mi].total_size - mdat_sample_saved[mi] - mdat_gap_by_idx[mi];
            mdat_new_total[mi] = new_tot;
            mdat_new_payload_start[mi] = out_cursor + mdats[mi].header_size;
            out_cursor += new_tot;
        } else {
            out_cursor += top[i].total_size;
        }
    }

    for (std::size_t mi = 0; mi < mdats.size(); ++mi) {
        if (strip_top[mdat_top_indices[mi]]) continue;
        uint64_t in_pos = mdats[mi].payload_start();
        uint64_t out_pos = mdat_new_payload_start[mi];
        for (std::size_t k = 0; k < mdat_chunks[mi].size(); ++k) {
            auto& cr = chunks[mdat_chunks[mi][k]];
            if (!mdat_drop_gap[mi][k]) {
                out_pos += (cr.orig_offset - in_pos);
            }
            cr.new_offset = out_pos;
            out_pos += cr.new_size;
            in_pos = cr.orig_offset + cr.orig_size;
        }
    }

    // patch stsz and stco/co64 inside moov_new
    std::vector<uint64_t> stco_off_by_track(tracks.size(), 0);
    for (std::size_t ti = 0; ti < tracks.size(); ++ti) {
        const auto& tr = tracks[ti];
        if (!tr.chunk_offsets.empty()) {
            stco_off_by_track[ti] = moov_plan.shift(tr.stco_entries_rel);
        }
        if (tr.cleanable_video && vplans[ti].shrunk_any) {
            const uint64_t stsz_off = moov_plan.shift(tr.stsz_entries_rel);
            for (uint32_t s = 0; s < tr.sample_count; ++s) {
                write_be32(moov_new.data() + stsz_off + static_cast<std::size_t>(s) * 4u,
                           vplans[ti].new_sizes[s]);
            }
        }
    }
    for (const auto& cr : chunks) {
        const auto& tr = tracks[cr.track_idx];
        const uint64_t stco_off = stco_off_by_track[cr.track_idx];
        if (tr.co64) {
            write_be64(moov_new.data() + stco_off + cr.chunk_idx * 8u, cr.new_offset);
        } else {
            if (cr.new_offset > std::numeric_limits<uint32_t>::max()) {
                msg.report(MessageLevel::error, "stco offset exceeds 32 bits");
                if (out_stats) *out_stats = st;
                return false;
            }
            write_be32(moov_new.data() + stco_off + cr.chunk_idx * 4u,
                       static_cast<uint32_t>(cr.new_offset));
        }
    }

    if (out_cursor >= file_size) {
        st.status = Status::unchanged;
        st.output_bytes = file_size;
        st.mp4_padding_saved_bytes = 0;
        st.mp4_mdat_gap_saved_bytes = 0;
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

    // pass 2: stream-write output to exclusive TempFile, verify before committing
    TempFile tf;
    if (!tf.create(output, err)) {
        msg.report(MessageLevel::error, err + ": " + output.u8string());
        if (out_stats) *out_stats = st;
        return false;
    }
    std::vector<char> sbuf(kStreamBufBytes);
    static constexpr uint8_t kMdatTag[4] = {'m', 'd', 'a', 't'};

    for (std::size_t i = 0; i < top.size(); ++i) {
        if (strip_top[i]) continue;
        if (static_cast<int>(i) == moov_idx) {
            if (!tf.write(moov_new.data(), moov_new.size())) {
                msg.report(MessageLevel::error, "failed writing ISOBMFF moov: " + output.u8string());
                if (out_stats) *out_stats = st;
                return false;
            }
        } else if (top_to_mdat[i] >= 0) {
            const std::size_t mi = static_cast<std::size_t>(top_to_mdat[i]);
            const Box& mb = mdats[mi];
            uint8_t hdr[16]{};
            if (mb.header_size == 16u) {
                write_be32(hdr, 1u);
                std::memcpy(hdr + 4, kMdatTag, 4);
                write_be64(hdr + 8, mdat_new_total[mi]);
            } else {
                write_be32(hdr, mb.explicit_size ? static_cast<uint32_t>(mdat_new_total[mi]) : 0u);
                std::memcpy(hdr + 4, kMdatTag, 4);
            }
            if (!tf.write(hdr, static_cast<std::size_t>(mb.header_size))) {
                msg.report(MessageLevel::error, "failed writing ISOBMFF mdat header: " + output.u8string());
                if (out_stats) *out_stats = st;
                return false;
            }

            uint64_t in_pos = mb.payload_start();
            for (std::size_t k = 0; k < mdat_chunks[mi].size(); ++k) {
                const auto& cr = chunks[mdat_chunks[mi][k]];
                if (!mdat_drop_gap[mi][k] && cr.orig_offset > in_pos) {
                    if (!stream_copy_range(in, tf, in_pos, cr.orig_offset - in_pos, sbuf)) {
                        msg.report(MessageLevel::error, "failed writing ISOBMFF gap: " + output.u8string());
                        if (out_stats) *out_stats = st;
                        return false;
                    }
                }
                const auto& tr = tracks[cr.track_idx];
                if (tr.cleanable_video && vplans[cr.track_idx].shrunk_any) {
                    if (!stream_write_cleaned_chunk(in, tf, tr.codec_cfg, vplans[cr.track_idx],
                                                    cr, tr.sample_sizes, cfg, sbuf)) {
                        msg.report(MessageLevel::error, "failed writing cleaned video chunk: " + output.u8string());
                        if (out_stats) *out_stats = st;
                        return false;
                    }
                } else {
                    if (!stream_copy_range(in, tf, cr.orig_offset, cr.orig_size, sbuf)) {
                        msg.report(MessageLevel::error, "failed writing ISOBMFF chunk: " + output.u8string());
                        if (out_stats) *out_stats = st;
                        return false;
                    }
                }
                in_pos = cr.orig_offset + cr.orig_size;
            }
            if (!mdat_drop_gap[mi][mdat_chunks[mi].size()] && mb.end() > in_pos) {
                if (!stream_copy_range(in, tf, in_pos, mb.end() - in_pos, sbuf)) {
                    msg.report(MessageLevel::error, "failed writing ISOBMFF tail: " + output.u8string());
                    if (out_stats) *out_stats = st;
                    return false;
                }
            }
        } else {
            if (!stream_copy_range(in, tf, top[i].start, top[i].total_size, sbuf)) {
                msg.report(MessageLevel::error, "failed writing ISOBMFF box: " + output.u8string());
                if (out_stats) *out_stats = st;
                return false;
            }
        }
    }

    if (!tf.flush_and_close(err)) {
        msg.report(MessageLevel::error, err + ": " + output.u8string());
        if (out_stats) *out_stats = st;
        return false;
    }

    if (cfg.verify && !verify_isobmff_equal(input, tf.path(), msg)) {
        msg.report(MessageLevel::error, "internal verification failed for " + input.u8string());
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
    st.output_bytes = out_cursor;
    if (out_stats) *out_stats = st;
    return true;
}

bool verify_isobmff_equal(const std::filesystem::path& a,
                          const std::filesystem::path& b,
                          Messages& msg) {
    ParsedIso pa, pb;
    if (!load_iso(a, pa) || !load_iso(b, pb)) {
        msg.report(MessageLevel::error, "verify_equal: failed to parse ISOBMFF files");
        return false;
    }

    std::vector<char> ba(kStreamBufBytes), bb(kStreamBufBytes);
    if (pa.file_size == pb.file_size &&
        stream_compare_range(pa.in, 0, pb.in, 0, pa.file_size, ba, bb)) {
        return true;
    }

    // fragmented -> defragmented comparison
    if (pa.has_moof && !pb.has_moof) {
        return verify_defrag_equal(pa, pb);
    }
    if (pa.has_moof || pb.has_moof) return false;

    if (pa.special.has_iloc || pb.special.has_iloc ||
        pa.special.has_drm || pb.special.has_drm ||
        pa.special.has_c2pa || pb.special.has_c2pa ||
        pa.special.has_gps || pb.special.has_gps ||
        pa.has_cmov || pb.has_cmov ||
        pa.has_unknown_offsets || pb.has_unknown_offsets) {
        return false;
    }
    if (pa.tracks.size() != pb.tracks.size()) return false;

    uint64_t total_samples_a = 0;
    bool any_untrusted_sound_const_size = false;
    for (const auto& tr : pa.tracks) {
        if (tr.is_hint || tr.external_dref || tr.has_subs) return false;
        total_samples_a += tr.sample_count;
        if (tr.sound_const_size_untrusted) any_untrusted_sound_const_size = true;
    }
    for (const auto& tr : pb.tracks) {
        if (tr.is_hint || tr.external_dref || tr.has_subs) return false;
    }
    if (pa.tracks.empty() || total_samples_a == 0u) return false;

    // compare all non-mdat, non-removable-padding top-level boxes byte-for-byte
    // (non-zero free/skip/wide boxes must be present with identical bytes in both files)
    std::vector<std::size_t> top_a, top_b;
    for (std::size_t i = 0; i < pa.top.size(); ++i) {
        if (!pa.top[i].is("mdat") && !is_removable_padding_stream(pa.in, pa.top[i])) top_a.push_back(i);
    }
    for (std::size_t i = 0; i < pb.top.size(); ++i) {
        if (!pb.top[i].is("mdat") && !is_removable_padding_stream(pb.in, pb.top[i])) top_b.push_back(i);
    }
    if (top_a.size() != top_b.size()) return false;
    for (std::size_t i = 0; i < top_a.size(); ++i) {
        const Box& bxa = pa.top[top_a[i]];
        const Box& bxb = pb.top[top_b[i]];
        if (std::memcmp(bxa.fourcc, bxb.fourcc, 4) != 0) return false;
        if (bxa.is("moov")) continue;
        if (bxa.payload_size() != bxb.payload_size()) return false;
        if (!stream_compare_range(pa.in, bxa.payload_start(), pb.in, bxb.payload_start(),
                                  bxa.payload_size(), ba, bb)) {
            return false;
        }
    }

    // normalize moov: strip only empty/all-zero padding and mask only cleaned video stsz + stco/co64
    auto normalize_moov = [](const ParsedIso& pi, std::vector<uint8_t>& norm) -> bool {
        MoovStripPlan plan;
        std::vector<Box> ancestors = {pi.moov_box};
        collect_moov_padding(pi.moov_buf.data(), pi.moov_box.start, pi.moov_box,
                             pi.moov_box.payload_start(), ancestors, plan, 0);
        plan.finalize();
        norm.clear();
        norm.reserve(pi.moov_buf.size());
        uint64_t cur = 0;
        for (const auto& [rstart, rlen] : plan.removed) {
            if (rstart > cur) {
                norm.insert(norm.end(),
                            pi.moov_buf.begin() + static_cast<std::ptrdiff_t>(cur),
                            pi.moov_buf.begin() + static_cast<std::ptrdiff_t>(rstart));
            }
            cur = rstart + rlen;
        }
        if (cur < pi.moov_buf.size()) {
            norm.insert(norm.end(),
                        pi.moov_buf.begin() + static_cast<std::ptrdiff_t>(cur),
                        pi.moov_buf.end());
        }
        for (const auto& [rel, dec] : plan.dec_by_rel) {
            const Box& bx = plan.box_by_rel.at(rel);
            if (!bx.explicit_size) continue;
            const uint64_t new_pos = plan.shift(rel);
            const uint64_t new_sz = bx.total_size - dec;
            if (bx.header_size == 16u) {
                if (new_pos + 16u > norm.size()) return false;
                write_be64(norm.data() + new_pos + 8u, new_sz);
            } else {
                if (new_pos + 4u > norm.size()) return false;
                write_be32(norm.data() + new_pos, static_cast<uint32_t>(new_sz));
            }
        }
        for (const auto& tr : pi.tracks) {
            if (tr.cleanable_video && tr.const_sample_size == 0u && tr.sample_count > 0u) {
                const uint64_t off = plan.shift(tr.stsz_entries_rel);
                const uint64_t len = static_cast<uint64_t>(tr.sample_count) * 4u;
                if (off + len > norm.size()) return false;
                std::memset(norm.data() + off, 0, static_cast<std::size_t>(len));
            }
            if (!tr.chunk_offsets.empty()) {
                const uint64_t off = plan.shift(tr.stco_entries_rel);
                const uint64_t len = static_cast<uint64_t>(tr.chunk_offsets.size()) * (tr.co64 ? 8u : 4u);
                if (off + len > norm.size()) return false;
                std::memset(norm.data() + off, 0, static_cast<std::size_t>(len));
            }
        }
        return true;
    };

    std::vector<uint8_t> norm_a, norm_b;
    if (!normalize_moov(pa, norm_a) || !normalize_moov(pb, norm_b) || norm_a != norm_b) {
        return false;
    }

    // verify every mdat and every unreferenced gap range independently
    std::vector<std::vector<std::size_t>> mca(pa.mdats.size()), mcb(pb.mdats.size());
    for (std::size_t i = 0; i < pa.chunks.size(); ++i) mca[pa.chunks[i].mdat_idx].push_back(i);
    for (std::size_t i = 0; i < pb.chunks.size(); ++i) mcb[pb.chunks[i].mdat_idx].push_back(i);

    std::size_t mia = 0;
    std::size_t mib = 0;
    while (mia < pa.mdats.size() || mib < pb.mdats.size()) {
        if (mia < pa.mdats.size() && mca[mia].empty()) {
            // orphan mdat in a: either kept identically in b, or dropped only if all-zero and sound stsz is trusted
            if (mib < pb.mdats.size() && mcb[mib].empty() &&
                pa.mdats[mia].payload_size() == pb.mdats[mib].payload_size() &&
                stream_compare_range(pa.in, pa.mdats[mia].payload_start(),
                                     pb.in, pb.mdats[mib].payload_start(),
                                     pa.mdats[mia].payload_size(), ba, bb)) {
                ++mia;
                ++mib;
                continue;
            }
            if (any_untrusted_sound_const_size ||
                !is_all_zero_stream(pa.in, pa.mdats[mia].payload_start(), pa.mdats[mia].payload_size())) {
                return false;
            }
            ++mia;
            continue;
        }
        if (mia >= pa.mdats.size() || mib >= pb.mdats.size()) return false;
        if (mca[mia].size() != mcb[mib].size()) return false;

        uint64_t pos_a = pa.mdats[mia].payload_start();
        uint64_t pos_b = pb.mdats[mib].payload_start();
        for (std::size_t k = 0; k < mca[mia].size(); ++k) {
            const auto& ca = pa.chunks[mca[mia][k]];
            const auto& cb = pb.chunks[mcb[mib][k]];
            if (ca.track_idx != cb.track_idx || ca.chunk_idx != cb.chunk_idx) return false;
            const uint64_t ga = ca.orig_offset - pos_a;
            const uint64_t gb = cb.orig_offset - pos_b;
            if (gb == ga) {
                if (ga > 0u && !stream_compare_range(pa.in, pos_a, pb.in, pos_b, ga, ba, bb)) return false;
            } else if (gb == 0u && ga > 0u) {
                if (any_untrusted_sound_const_size || !is_removable_mdat_gap(pa.in, pos_a, ca.orig_offset)) {
                    return false;
                }
            } else {
                return false;
            }
            pos_a = ca.orig_offset + ca.orig_size;
            pos_b = cb.orig_offset + cb.orig_size;
        }
        const uint64_t ta_tail = pa.mdats[mia].end() - pos_a;
        const uint64_t tb_tail = pb.mdats[mib].end() - pos_b;
        if (tb_tail == ta_tail) {
            if (ta_tail > 0u && !stream_compare_range(pa.in, pos_a, pb.in, pos_b, ta_tail, ba, bb)) {
                return false;
            }
        } else if (tb_tail == 0u && ta_tail > 0u) {
            if (any_untrusted_sound_const_size || !is_removable_mdat_gap(pa.in, pos_a, pa.mdats[mia].end())) {
                return false;
            }
        } else {
            return false;
        }
        ++mia;
        ++mib;
    }

    // verify every track's chunks and samples
    for (std::size_t ti = 0; ti < pa.tracks.size(); ++ti) {
        const auto& ta = pa.tracks[ti];
        const auto& tb = pb.tracks[ti];
        if (ta.cleanable_video != tb.cleanable_video ||
            ta.codec_cfg.codec != tb.codec_cfg.codec ||
            ta.co64 != tb.co64 ||
            ta.sample_count != tb.sample_count ||
            ta.chunk_offsets.size() != tb.chunk_offsets.size()) {
            return false;
        }

        std::vector<const ChunkRef*> ca(ta.chunk_offsets.size(), nullptr);
        std::vector<const ChunkRef*> cb(tb.chunk_offsets.size(), nullptr);
        for (const auto& c : pa.chunks) if (c.track_idx == ti) ca[c.chunk_idx] = &c;
        for (const auto& c : pb.chunks) if (c.track_idx == ti) cb[c.chunk_idx] = &c;

        std::vector<SampleLoc> la, lb;
        la.reserve(ta.sample_count);
        lb.reserve(tb.sample_count);
        for (std::size_t ci = 0; ci < ca.size(); ++ci) {
            if (!ca[ci] || !cb[ci] || ca[ci]->sample_count != cb[ci]->sample_count) return false;
            uint64_t oa = ca[ci]->orig_offset;
            uint64_t ob = cb[ci]->orig_offset;
            for (uint32_t k = 0; k < ca[ci]->sample_count; ++k) {
                const uint32_t sidx = ca[ci]->first_sample + k;
                const uint32_t sza = ta.const_sample_size > 0u ? ta.const_sample_size : ta.sample_sizes[sidx];
                const uint32_t szb = tb.const_sample_size > 0u ? tb.const_sample_size : tb.sample_sizes[sidx];
                la.push_back({oa, sza});
                lb.push_back({ob, szb});
                oa += sza;
                ob += szb;
            }
        }
        if (!compare_track_samples_stream(pa.in, pb.in, ta, la, lb)) return false;
    }

    return true;
}

} // namespace vidclean::detail
