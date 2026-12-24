#include "vidclean.hpp"
#include "codec_clean.hpp"
#include "io_util.hpp"

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

#ifndef _WIN32
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace fs = std::filesystem;
using namespace vidclean;
using namespace vidclean::detail;

namespace {

int g_failures = 0;

void expect(bool cond, const char* expr, int line) {
    if (!cond) {
        std::fprintf(stderr, "FAIL line %d: %s\n", line, expr);
        ++g_failures;
    }
}

#define EXPECT(x) expect((x), #x, __LINE__)

std::vector<uint8_t> make_box(const char (&tag)[5], const std::vector<uint8_t>& payload, bool largesize = false) {
    const std::size_t hsz = largesize ? 16u : 8u;
    const uint64_t total = hsz + payload.size();
    std::vector<uint8_t> b(static_cast<std::size_t>(total), 0);
    if (largesize) {
        write_be32(b.data(), 1u);
        std::memcpy(b.data() + 4, tag, 4);
        write_be64(b.data() + 8, total);
    } else {
        write_be32(b.data(), static_cast<uint32_t>(total));
        std::memcpy(b.data() + 4, tag, 4);
    }
    if (!payload.empty()) std::memcpy(b.data() + hsz, payload.data(), payload.size());
    return b;
}

void append_vec(std::vector<uint8_t>& dst, const std::vector<uint8_t>& src) {
    dst.insert(dst.end(), src.begin(), src.end());
}

void write_bytes(const fs::path& p, const std::vector<uint8_t>& data) {
    std::ofstream o(p, std::ios::binary | std::ios::trunc);
    o.write(reinterpret_cast<const char*>(data.data()), static_cast<std::streamsize>(data.size()));
}

std::vector<uint8_t> read_bytes(const fs::path& p) {
    std::ifstream in(p, std::ios::binary | std::ios::ate);
    if (!in) return {};
    const auto sz = static_cast<std::size_t>(in.tellg());
    in.seekg(0);
    std::vector<uint8_t> d(sz);
    if (sz > 0u) in.read(reinterpret_cast<char*>(d.data()), static_cast<std::streamsize>(sz));
    return d;
}

std::vector<uint8_t> lp_nal(const std::vector<uint8_t>& nal, uint8_t width = 4) {
    std::vector<uint8_t> out;
    append_be_n(out, static_cast<uint32_t>(nal.size()), width);
    append_vec(out, nal);
    return out;
}

// builds a valid avcC box for given sps and pps
std::vector<uint8_t> make_avcc_payload(const std::vector<uint8_t>& sps,
                                       const std::vector<uint8_t>& pps,
                                       uint8_t nal_len_size = 4) {
    std::vector<uint8_t> p = {
        1, sps[1], sps[2], sps[3],
        static_cast<uint8_t>(0xFCu | ((nal_len_size - 1u) & 3u)),
        0xE1u
    };
    append_be16(p, static_cast<uint16_t>(sps.size()));
    append_vec(p, sps);
    p.push_back(1u);
    append_be16(p, static_cast<uint16_t>(pps.size()));
    append_vec(p, pps);
    return p;
}

// builds a valid hvcC box for given vps, sps, pps
std::vector<uint8_t> make_hvcc_payload(const std::vector<uint8_t>& vps,
                                       const std::vector<uint8_t>& sps,
                                       const std::vector<uint8_t>& pps,
                                       uint8_t nal_len_size = 4) {
    std::vector<uint8_t> p(23, 0);
    p[0] = 1u;
    p[21] = static_cast<uint8_t>(0xFCu | ((nal_len_size - 1u) & 3u));
    p[22] = 3u; // 3 arrays
    auto add_arr = [&](uint8_t nt, const std::vector<uint8_t>& nal) {
        p.push_back(static_cast<uint8_t>(0x80u | nt));
        append_be16(p, 1u);
        append_be16(p, static_cast<uint16_t>(nal.size()));
        append_vec(p, nal);
    };
    add_arr(32u, vps);
    add_arr(33u, sps);
    add_arr(34u, pps);
    return p;
}

std::vector<uint8_t> make_visual_stsd(const char (&fourcc)[5],
                                      const char (&cfg_tag)[5],
                                      const std::vector<uint8_t>& cfg_payload) {
    std::vector<uint8_t> entry_payload(78, 0);
    entry_payload[7] = 1; // data_ref_idx = 1
    write_be16(entry_payload.data() + 24, 160);
    write_be16(entry_payload.data() + 26, 120);
    append_vec(entry_payload, make_box(cfg_tag, cfg_payload));
    const auto entry = make_box(fourcc, entry_payload);

    std::vector<uint8_t> stsd_p(8, 0);
    write_be32(stsd_p.data() + 4, 1u);
    append_vec(stsd_p, entry);
    return make_box("stsd", stsd_p);
}

std::vector<uint8_t> make_sound_stsd(const char (&fourcc)[5]) {
    std::vector<uint8_t> entry_payload(28, 0);
    entry_payload[7] = 1;
    const auto entry = make_box(fourcc, entry_payload);
    std::vector<uint8_t> stsd_p(8, 0);
    write_be32(stsd_p.data() + 4, 1u);
    append_vec(stsd_p, entry);
    return make_box("stsd", stsd_p);
}

std::vector<uint8_t> make_dinf(bool self_contained = true) {
    std::vector<uint8_t> url_p(4, 0);
    if (self_contained) url_p[3] = 1;
    const auto url = make_box("url ", url_p);
    std::vector<uint8_t> dref_p(8, 0);
    write_be32(dref_p.data() + 4, 1u);
    append_vec(dref_p, url);
    return make_box("dinf", make_box("dref", dref_p));
}

std::vector<uint8_t> make_mvhd(uint32_t timescale, uint32_t duration) {
    std::vector<uint8_t> p(96, 0);
    write_be32(p.data() + 12, timescale);
    write_be32(p.data() + 16, duration);
    write_be32(p.data() + 20, 0x00010000u);
    write_be16(p.data() + 24, 0x0100u);
    write_be32(p.data() + 92, 3u);
    return make_box("mvhd", p);
}

std::vector<uint8_t> make_tkhd(uint32_t track_id, uint32_t duration) {
    std::vector<uint8_t> p(84, 0);
    p[3] = 3u;
    write_be32(p.data() + 12, track_id);
    write_be32(p.data() + 20, duration);
    return make_box("tkhd", p);
}

std::vector<uint8_t> make_mdhd(uint32_t timescale, uint32_t duration) {
    std::vector<uint8_t> p(24, 0);
    write_be32(p.data() + 12, timescale);
    write_be32(p.data() + 16, duration);
    return make_box("mdhd", p);
}

std::vector<uint8_t> make_hdlr(const char (&handler)[5]) {
    std::vector<uint8_t> p(25, 0);
    std::memcpy(p.data() + 8, handler, 4);
    return make_box("hdlr", p);
}

std::vector<uint8_t> make_ftyp() {
    const std::vector<uint8_t> p = {'i','s','o','m', 0,0,2,0, 'i','s','o','m','i','s','o','6','m','p','4','1'};
    return make_box("ftyp", p);
}

// canonical minimal valid H.264 SPS (sps_id=0), SPS_alt (sps_id=0 diff), and PPS (pps_id=0)
const std::vector<uint8_t> kH264Sps0 = {0x67, 0x64, 0x00, 0x1E, 0xAC, 0xD9, 0x40, 0x50, 0x05, 0xBB, 0x01, 0x10};
const std::vector<uint8_t> kH264Sps1 = {0x67, 0x64, 0x00, 0x1F, 0xAC, 0xD9, 0x40, 0x50, 0x05, 0xBB, 0x01, 0x10};
const std::vector<uint8_t> kH264Pps0 = {0x68, 0xEB, 0xE3, 0xCB, 0x22, 0xC0};

// canonical minimal valid HEVC VPS, SPS, PPS
const std::vector<uint8_t> kHevcVps0 = {0x40, 0x01, 0x0C, 0x01, 0xFF, 0xFF, 0x01, 0x60};
const std::vector<uint8_t> kHevcSps0 = {0x42, 0x01, 0x01, 0x01, 0x60, 0x00, 0x00, 0x03, 0x00, 0x90};
const std::vector<uint8_t> kHevcSps1 = {0x42, 0x01, 0x01, 0x01, 0x60, 0x00, 0x00, 0x03, 0x00, 0xB0};
const std::vector<uint8_t> kHevcPps0 = {0x44, 0x01, 0xC1, 0x72, 0xB4, 0x62, 0x40};

// ============================================================================
// Suite 1: H.264 framing & SEI RBSP
// ============================================================================
void test_h264_framing() {
    Config cfg;
    const std::vector<std::vector<uint8_t>> cfg_sets = {kH264Sps0, kH264Pps0};

    // filler NAL (12), AUD (9), dup SPS/PPS, pure filler SEI (type 3), mixed SEI (type 5 with EPB + type 3), IDR (5)
    const std::vector<uint8_t> aud = {0x09, 0x10};
    const std::vector<uint8_t> filler = {0x0C, 0xFF, 0xFF, 0xFF, 0xFF, 0x80};
    const std::vector<uint8_t> sei_pure_filler = {0x06, 0x03, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0x80};
    // mixed SEI: type 5 (user_data_unregistered, 6 bytes containing 00 00 03 00 EPB) + type 3 (filler, 5x 0xFF)
    const std::vector<uint8_t> sei_mixed = {
        0x06,
        0x05, 0x06, 0x00, 0x00, 0x03, 0x00, 0xAA, 0xBB, 0xCC,
        0x03, 0x05, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
        0x80
    };
    const std::vector<uint8_t> idr = {0x65, 0x88, 0x84, 0x21, 0xA0, 0x11, 0x22, 0x33};

    for (uint8_t w : {uint8_t{1}, uint8_t{2}, uint8_t{3}, uint8_t{4}}) {
        std::vector<uint8_t> sample;
        append_vec(sample, lp_nal(aud, w));
        append_vec(sample, lp_nal(kH264Sps0, w));
        append_vec(sample, lp_nal(kH264Pps0, w));
        append_vec(sample, lp_nal(sei_pure_filler, w));
        append_vec(sample, lp_nal(sei_mixed, w));
        append_vec(sample, lp_nal(idr, w));
        append_vec(sample, lp_nal(filler, w));

        const auto sr = clean_sample(sample.data(), sample.size(), VideoCodec::h264, w, cfg_sets, true, cfg);
        EXPECT(sr.parsed);
        EXPECT(sr.shrunk);
        EXPECT(!sr.param_set_modified);
        EXPECT(sr.aud_saved_bytes == w + aud.size());
        EXPECT(sr.filler_saved_bytes == w + filler.size());
        EXPECT(sr.dup_param_saved_bytes == (w + kH264Sps0.size()) + (w + kH264Pps0.size()));
        EXPECT(sr.sei_filler_saved_bytes == (w + sei_pure_filler.size()) + 7u);
        EXPECT(verify_sample_equal(sample.data(), sample.size(), sr.data.data(), sr.data.size(),
                                   VideoCodec::h264, w, cfg_sets, true, true, true));

        // idempotence
        const auto sr2 = clean_sample(sr.data.data(), sr.data.size(), VideoCodec::h264, w, cfg_sets, true, cfg);
        EXPECT(sr2.parsed && !sr2.shrunk && sr2.data == sr.data);

        // negative control: flipping a byte in user_data_unregistered payload must fail verifier
        auto mutated = sr.data;
        mutated[w + 5] ^= 0x01u;
        EXPECT(!verify_sample_equal(sample.data(), sample.size(), mutated.data(), mutated.size(),
                                    VideoCodec::h264, w, cfg_sets, true, true, true));
    }

    // avc3 (allow_dup_param_strip == false) must keep SPS/PPS
    {
        std::vector<uint8_t> sample;
        append_vec(sample, lp_nal(kH264Sps0, 4));
        append_vec(sample, lp_nal(idr, 4));
        const auto sr = clean_sample(sample.data(), sample.size(), VideoCodec::h264, 4, cfg_sets, false, cfg);
        EXPECT(sr.parsed && !sr.shrunk && sr.data == sample);
    }

    // mid-stream parameter set change: new SPS1 triggers param_set_modified and prevents stripping subsequent PPS0
    {
        std::vector<uint8_t> sample;
        append_vec(sample, lp_nal(kH264Sps1, 4));
        append_vec(sample, lp_nal(kH264Pps0, 4));
        append_vec(sample, lp_nal(idr, 4));
        const auto sr = clean_sample(sample.data(), sample.size(), VideoCodec::h264, 4, cfg_sets, true, cfg);
        EXPECT(sr.parsed && sr.param_set_modified && !sr.shrunk && sr.data == sample);
    }

    // sample consisting solely of filler must never become empty
    {
        const auto only_filler = lp_nal(filler, 4);
        const auto sr = clean_sample(only_filler.data(), only_filler.size(), VideoCodec::h264, 4, cfg_sets, true, cfg);
        EXPECT(sr.parsed && !sr.shrunk && sr.data == only_filler);
    }

    // forbidden_zero_bit == 1 must be skipped cleanly
    {
        std::vector<uint8_t> bad = lp_nal({0x8C, 0xFF, 0x80}, 4);
        const auto sr = clean_sample(bad.data(), bad.size(), VideoCodec::h264, 4, cfg_sets, true, cfg);
        EXPECT(!sr.parsed && !sr.shrunk && sr.data == bad);
    }
}

// ============================================================================
// Suite 2: HEVC framing & SEI RBSP
// ============================================================================
void test_hevc_framing() {
    Config cfg;
    const std::vector<std::vector<uint8_t>> cfg_sets = {kHevcVps0, kHevcSps0, kHevcPps0};

    const std::vector<uint8_t> aud = {0x46, 0x01, 0x50};               // AUD_NUT 35
    const std::vector<uint8_t> fd = {0x4C, 0x01, 0xFF, 0xFF, 0x80};    // FD_NUT 38
    const std::vector<uint8_t> prefix_sei = {0x4E, 0x01, 0x03, 0x03, 0xFF, 0xFF, 0xFF, 0x80}; // type 39 pure filler
    const std::vector<uint8_t> suffix_sei = {
        0x50, 0x01,
        0x05, 0x03, 0x11, 0x22, 0x33,
        0x03, 0x02, 0xFF, 0xFF,
        0x80
    }; // type 40 mixed
    const std::vector<uint8_t> idr = {0x26, 0x01, 0xAF, 0x08, 0x42, 0x99};

    std::vector<uint8_t> sample;
    append_vec(sample, lp_nal(aud, 4));
    append_vec(sample, lp_nal(kHevcVps0, 4));
    append_vec(sample, lp_nal(kHevcSps0, 4));
    append_vec(sample, lp_nal(kHevcPps0, 4));
    append_vec(sample, lp_nal(prefix_sei, 4));
    append_vec(sample, lp_nal(idr, 4));
    append_vec(sample, lp_nal(suffix_sei, 4));
    append_vec(sample, lp_nal(fd, 4));

    const auto sr = clean_sample(sample.data(), sample.size(), VideoCodec::hevc, 4, cfg_sets, true, cfg);
    EXPECT(sr.parsed && sr.shrunk && !sr.param_set_modified);
    EXPECT(sr.aud_saved_bytes == 4u + aud.size());
    EXPECT(sr.filler_saved_bytes == 4u + fd.size());
    EXPECT(sr.dup_param_saved_bytes == 12u + kHevcVps0.size() + kHevcSps0.size() + kHevcPps0.size());
    EXPECT(sr.sei_filler_saved_bytes == (4u + prefix_sei.size()) + 4u);
    EXPECT(verify_sample_equal(sample.data(), sample.size(), sr.data.data(), sr.data.size(),
                               VideoCodec::hevc, 4, cfg_sets, true, true, true));

    // hev1 (allow_dup_param_strip = false) keeps VPS/SPS/PPS
    const auto sr_hev1 = clean_sample(sample.data(), sample.size(), VideoCodec::hevc, 4, cfg_sets, false, cfg);
    EXPECT(sr_hev1.parsed && sr_hev1.shrunk && sr_hev1.dup_param_saved_bytes == 0u);
    EXPECT(verify_sample_equal(sample.data(), sample.size(), sr_hev1.data.data(), sr_hev1.data.size(),
                               VideoCodec::hevc, 4, cfg_sets, false, true, true));

    // mid-stream SPS change
    std::vector<uint8_t> mod_s;
    append_vec(mod_s, lp_nal(kHevcSps1, 4));
    append_vec(mod_s, lp_nal(idr, 4));
    const auto sr_mod = clean_sample(mod_s.data(), mod_s.size(), VideoCodec::hevc, 4, cfg_sets, true, cfg);
    EXPECT(sr_mod.parsed && sr_mod.param_set_modified && !sr_mod.shrunk);
}

// ============================================================================
// Suite 3: AV1 OBU framing (padding, TD, non-minimal LEB128, ext header)
// ============================================================================
void test_av1_framing() {
    Config cfg;
    const std::vector<std::vector<uint8_t>> empty_cfg;

    // OBU_TD (type 2, has_size=1, size=0)
    // OBU_SEQUENCE_HEADER (type 1, has_size=1, non-minimal 4-byte LEB128 for size 5)
    // OBU_FRAME (type 6, has_ext=1, ext=0x28, has_size=1, non-minimal 3-byte LEB128 for size 4)
    // OBU_PADDING (type 15, has_size=1, size=6)
    std::vector<uint8_t> sample = {
        0x12, 0x00,                                     // OBU_TD (2 bytes)
        0x0A, 0x85, 0x80, 0x80, 0x00, 1, 2, 3, 4, 5,    // SEQ_HDR (4B LEB128 -> 1B, saves 3B)
        0x36, 0x28, 0x84, 0x80, 0x00, 9, 8, 7, 6,       // FRAME + ext (3B LEB128 -> 1B, saves 2B)
        0x7A, 0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00  // PADDING (8 bytes)
    };

    const auto sr = clean_sample(sample.data(), sample.size(), VideoCodec::av1, 0, empty_cfg, false, cfg);
    EXPECT(sr.parsed && sr.shrunk);
    EXPECT(sr.av1_td_saved_bytes == 2u);
    EXPECT(sr.av1_leb128_saved_bytes == 5u);
    EXPECT(sr.filler_saved_bytes == 8u);
    EXPECT(sr.data.size() == sample.size() - 15u);
    EXPECT(verify_sample_equal(sample.data(), sample.size(), sr.data.data(), sr.data.size(),
                               VideoCodec::av1, 0, empty_cfg, false, false, true));

    // idempotence
    const auto sr2 = clean_sample(sr.data.data(), sr.data.size(), VideoCodec::av1, 0, empty_cfg, false, cfg);
    EXPECT(sr2.parsed && !sr2.shrunk && sr2.data == sr.data);

    // last OBU without size field (has_size=0) preserved
    std::vector<uint8_t> no_sz_last = {0x12, 0x00, 0x30, 0xAA, 0xBB, 0xCC};
    const auto sr3 = clean_sample(no_sz_last.data(), no_sz_last.size(), VideoCodec::av1, 0, empty_cfg, false, cfg);
    EXPECT(sr3.parsed && sr3.shrunk && sr3.data == (std::vector<uint8_t>{0x30, 0xAA, 0xBB, 0xCC}));
    EXPECT(verify_sample_equal(no_sz_last.data(), no_sz_last.size(), sr3.data.data(), sr3.data.size(),
                               VideoCodec::av1, 0, empty_cfg, false, false, true));

    // forbidden_bit == 1 rejected cleanly
    std::vector<uint8_t> bad = {0x92, 0x00, 0x32, 0x01, 0xAA};
    const auto sr_bad = clean_sample(bad.data(), bad.size(), VideoCodec::av1, 0, empty_cfg, false, cfg);
    EXPECT(!sr_bad.parsed && !sr_bad.shrunk && sr_bad.data == bad);
}

// builds a synthetic non-fragmented MP4 with H.264 video track, optional gaps, padding, co64/largesize
std::vector<uint8_t> make_synthetic_mp4(const std::vector<std::vector<uint8_t>>& samples,
                                        bool is_avc1,
                                        std::size_t top_free_bytes,
                                        std::size_t nested_free_bytes,
                                        std::size_t mdat_leading_gap,
                                        std::size_t mdat_mid_gap,
                                        bool use_co64,
                                        bool largesize_mdat,
                                        bool add_empty_tail_chunk = false,
                                        const std::vector<uint8_t>* extra_moov_child = nullptr,
                                        bool add_leading_free_before_unknown = false,
                                        uint8_t pad_byte = 0x00u) {
    const auto ftyp = make_ftyp();
    const auto top_free = top_free_bytes ? make_box("free", std::vector<uint8_t>(top_free_bytes, 0)) : std::vector<uint8_t>{};

    // stbl
    std::vector<uint8_t> stts_p(16, 0);
    write_be32(stts_p.data() + 4, 1u);
    write_be32(stts_p.data() + 8, static_cast<uint32_t>(samples.size()));
    write_be32(stts_p.data() + 12, 1000u);

    const std::size_t n_chunks = samples.size() + (add_empty_tail_chunk ? 1u : 0u);
    std::vector<uint8_t> stsc_p;
    append_be32(stsc_p, 0u);
    append_be32(stsc_p, add_empty_tail_chunk ? 2u : 1u);
    append_be32(stsc_p, 1u);
    append_be32(stsc_p, 1u);
    append_be32(stsc_p, 1u);
    if (add_empty_tail_chunk) {
        append_be32(stsc_p, static_cast<uint32_t>(n_chunks));
        append_be32(stsc_p, 0u);
        append_be32(stsc_p, 1u);
    }

    std::vector<uint8_t> stsz_p;
    append_be32(stsz_p, 0u);
    append_be32(stsz_p, 0u);
    append_be32(stsz_p, static_cast<uint32_t>(samples.size()));
    for (const auto& s : samples) append_be32(stsz_p, static_cast<uint32_t>(s.size()));

    auto build_with_offsets = [&](const std::vector<uint64_t>& offs) {
        std::vector<uint8_t> stco_p;
        append_be32(stco_p, 0u);
        append_be32(stco_p, static_cast<uint32_t>(offs.size()));
        for (uint64_t o : offs) {
            if (use_co64) append_be64(stco_p, o);
            else append_be32(stco_p, static_cast<uint32_t>(o));
        }

        std::vector<uint8_t> stbl_p;
        append_vec(stbl_p, make_visual_stsd(is_avc1 ? "avc1" : "avc3", "avcC",
                                            make_avcc_payload(kH264Sps0, kH264Pps0)));
        append_vec(stbl_p, make_box("stts", stts_p));
        append_vec(stbl_p, make_box("stsc", stsc_p));
        append_vec(stbl_p, make_box("stsz", stsz_p));
        append_vec(stbl_p, make_box(use_co64 ? "co64" : "stco", stco_p));

        std::vector<uint8_t> minf_p;
        append_vec(minf_p, make_box("vmhd", std::vector<uint8_t>(12, 0)));
        append_vec(minf_p, make_dinf(true));
        append_vec(minf_p, make_box("stbl", stbl_p));

        std::vector<uint8_t> mdia_p;
        append_vec(mdia_p, make_mdhd(30000u, static_cast<uint32_t>(samples.size() * 1000u)));
        append_vec(mdia_p, make_hdlr("vide"));
        append_vec(mdia_p, make_box("minf", minf_p));

        std::vector<uint8_t> trak_p;
        append_vec(trak_p, make_tkhd(1u, static_cast<uint32_t>(samples.size() * 1000u)));
        append_vec(trak_p, make_box("mdia", mdia_p));
        if (nested_free_bytes > 0u) {
            std::vector<uint8_t> meta_p(4, 0);
            append_vec(meta_p, make_box("free", std::vector<uint8_t>(nested_free_bytes, pad_byte)));
            append_vec(trak_p, make_box("udta", make_box("meta", meta_p)));
        }

        std::vector<uint8_t> moov_p;
        append_vec(moov_p, make_mvhd(30000u, static_cast<uint32_t>(samples.size() * 1000u)));
        append_vec(moov_p, make_box("trak", trak_p));
        if (extra_moov_child) append_vec(moov_p, *extra_moov_child);
        return make_box("moov", moov_p);
    };

    std::vector<uint8_t> mdat_payload;
    mdat_payload.insert(mdat_payload.end(), mdat_leading_gap, pad_byte);
    std::vector<uint64_t> rel_offs;
    for (std::size_t i = 0; i < samples.size(); ++i) {
        if (i > 0u && mdat_mid_gap > 0u) mdat_payload.insert(mdat_payload.end(), mdat_mid_gap, pad_byte);
        rel_offs.push_back(mdat_payload.size());
        append_vec(mdat_payload, samples[i]);
    }
    if (add_empty_tail_chunk) rel_offs.push_back(mdat_payload.size());

    std::vector<uint8_t> lead;
    if (add_leading_free_before_unknown) {
        append_vec(lead, make_box("free", std::vector<uint8_t>(16, 0)));
        append_vec(lead, make_box("zzzz", std::vector<uint8_t>{1, 2, 3, 4}));
    } else {
        append_vec(lead, ftyp);
        append_vec(lead, top_free);
    }

    const auto moov_dummy = build_with_offsets(std::vector<uint64_t>(n_chunks, 0));
    const uint64_t mdat_hdr = largesize_mdat ? 16u : 8u;
    const uint64_t mdat_data_start = lead.size() + moov_dummy.size() + mdat_hdr;
    std::vector<uint64_t> abs_offs(n_chunks);
    for (std::size_t i = 0; i < n_chunks; ++i) abs_offs[i] = mdat_data_start + rel_offs[i];

    std::vector<uint8_t> file;
    append_vec(file, lead);
    append_vec(file, build_with_offsets(abs_offs));
    append_vec(file, make_box("mdat", mdat_payload, largesize_mdat));
    return file;
}

// ============================================================================
// Suite 4: ISOBMFF padding, mdat gaps, mid-stream param change, co64, leading-free, symlink/0600
// ============================================================================
void test_isobmff_nonfrag(const fs::path& dir) {
    const std::vector<uint8_t> aud = {0x09, 0x10};
    const std::vector<uint8_t> filler(64, 0xFF);
    std::vector<uint8_t> filler_nal = {0x0C};
    filler_nal.insert(filler_nal.end(), filler.begin(), filler.end());
    filler_nal.push_back(0x80);
    const std::vector<uint8_t> idr = {0x65, 0x88, 0x84, 0x21, 0xA0};
    const std::vector<uint8_t> non_idr = {0x41, 0x9A, 0x22, 0x33, 0x44};

    // sample 0: AUD + dup SPS0 + dup PPS0 + IDR + filler
    // sample 1: NEW SPS1 (mid-stream change!) + non_idr
    // sample 2: switch BACK to SPS0 (must NOT be stripped!) + non_idr + filler
    std::vector<uint8_t> s0, s1, s2;
    append_vec(s0, lp_nal(aud)); append_vec(s0, lp_nal(kH264Sps0)); append_vec(s0, lp_nal(kH264Pps0));
    append_vec(s0, lp_nal(idr)); append_vec(s0, lp_nal(filler_nal));
    append_vec(s1, lp_nal(kH264Sps1)); append_vec(s1, lp_nal(non_idr));
    append_vec(s2, lp_nal(kH264Sps0)); append_vec(s2, lp_nal(non_idr)); append_vec(s2, lp_nal(filler_nal));

    const auto mp4 = make_synthetic_mp4({s0, s1, s2}, true, 128, 64, 32, 40, true, true, true);
    const fs::path in_p = dir / "nonfrag.mp4";
    const fs::path out_p = dir / "nonfrag_out.mp4";
    const fs::path out2_p = dir / "nonfrag_out2.mp4";
    write_bytes(in_p, mp4);

    Config cfg;
    Stats st;
    EXPECT(clean_file(in_p, out_p, cfg, &st));
    EXPECT(st.format == ContainerFormat::isobmff);
    EXPECT(st.output_bytes < st.input_bytes);
    EXPECT(st.mp4_padding_saved_bytes == (128u + 8u) + (64u + 8u));
    EXPECT(st.mp4_mdat_gap_saved_bytes == 32u + 40u + 40u);
    EXPECT(st.filler_saved_bytes == 2u * (4u + filler_nal.size()));
    EXPECT(st.aud_saved_bytes == 4u + aud.size());
    // ONLY sample 0's SPS0+PPS0 stripped; sample 2's switch-back SPS0 MUST be preserved!
    EXPECT(st.dup_param_saved_bytes == (4u + kH264Sps0.size()) + (4u + kH264Pps0.size()));
    EXPECT(verify_equal(in_p, out_p));

    // idempotence
    Stats st2;
    EXPECT(clean_file(out_p, out2_p, cfg, &st2));
    EXPECT(read_bytes(out_p) == read_bytes(out2_p));

    // verify --no-compact-mdat preserves mdat gaps and passes verify_equal
    Config no_gap = cfg;
    no_gap.compact_mdat_gaps = false;
    const fs::path out_ng = dir / "nonfrag_nogap.mp4";
    Stats st_ng;
    EXPECT(clean_file(in_p, out_ng, no_gap, &st_ng));
    EXPECT(st_ng.mp4_mdat_gap_saved_bytes == 0u);
    EXPECT(st_ng.output_bytes == st.output_bytes + 112u);
    EXPECT(verify_equal(in_p, out_ng));

    // leading free before unrecognized box must NOT be stripped
    const auto lead_mp4 = make_synthetic_mp4({s0}, true, 0, 32, 0, 0, false, false, false, nullptr, true);
    const fs::path lead_in = dir / "lead_free.mp4";
    const fs::path lead_out = dir / "lead_free_out.mp4";
    write_bytes(lead_in, lead_mp4);
    EXPECT(clean_file(lead_in, lead_out, cfg));
    const auto lead_res = read_bytes(lead_out);
    EXPECT(lead_res.size() >= 8u && std::memcmp(lead_res.data() + 4, "free", 4) == 0);
    EXPECT(detect_format(lead_out) == ContainerFormat::isobmff);
    EXPECT(verify_equal(lead_in, lead_out));

    // verify hevc hvc1 vs hev1 and av1 av01 inside ISOBMFF containers
    {
        auto make_custom_mp4 = [&](const char (&fourcc)[5], const char (&cfg_tag)[5],
                                   const std::vector<uint8_t>& cfg_p,
                                   const std::vector<uint8_t>& sample_bytes) {
            std::vector<uint8_t> stts_p(16, 0);
            write_be32(stts_p.data() + 4, 1u);
            write_be32(stts_p.data() + 8, 1u);
            write_be32(stts_p.data() + 12, 1000u);
            std::vector<uint8_t> stsc_p(20, 0);
            write_be32(stsc_p.data() + 4, 1u);
            write_be32(stsc_p.data() + 8, 1u);
            write_be32(stsc_p.data() + 12, 1u);
            write_be32(stsc_p.data() + 16, 1u);
            std::vector<uint8_t> stsz_p(16, 0);
            write_be32(stsz_p.data() + 8, 1u);
            write_be32(stsz_p.data() + 12, static_cast<uint32_t>(sample_bytes.size()));

            auto build_m = [&](uint32_t off) {
                std::vector<uint8_t> stco_p(12, 0);
                write_be32(stco_p.data() + 4, 1u);
                write_be32(stco_p.data() + 8, off);
                std::vector<uint8_t> stbl_p;
                append_vec(stbl_p, make_visual_stsd(fourcc, cfg_tag, cfg_p));
                append_vec(stbl_p, make_box("stts", stts_p));
                append_vec(stbl_p, make_box("stsc", stsc_p));
                append_vec(stbl_p, make_box("stsz", stsz_p));
                append_vec(stbl_p, make_box("stco", stco_p));
                std::vector<uint8_t> minf_p;
                append_vec(minf_p, make_box("vmhd", std::vector<uint8_t>(12, 0)));
                append_vec(minf_p, make_dinf(true));
                append_vec(minf_p, make_box("stbl", stbl_p));
                std::vector<uint8_t> mdia_p;
                append_vec(mdia_p, make_mdhd(30000u, 1000u));
                append_vec(mdia_p, make_hdlr("vide"));
                append_vec(mdia_p, make_box("minf", minf_p));
                std::vector<uint8_t> trak_p;
                append_vec(trak_p, make_tkhd(1u, 1000u));
                append_vec(trak_p, make_box("mdia", mdia_p));
                std::vector<uint8_t> moov_p;
                append_vec(moov_p, make_mvhd(30000u, 1000u));
                append_vec(moov_p, make_box("trak", trak_p));
                return make_box("moov", moov_p);
            };
            const auto ftyp = make_ftyp();
            const auto m0 = build_m(0u);
            const uint32_t mdat_off = static_cast<uint32_t>(ftyp.size() + m0.size() + 8u);
            std::vector<uint8_t> out;
            append_vec(out, ftyp);
            append_vec(out, build_m(mdat_off));
            append_vec(out, make_box("mdat", sample_bytes));
            return out;
        };

        std::vector<uint8_t> hevc_s;
        append_vec(hevc_s, lp_nal(kHevcVps0));
        append_vec(hevc_s, lp_nal(kHevcSps0));
        append_vec(hevc_s, lp_nal(kHevcPps0));
        append_vec(hevc_s, lp_nal({0x26, 0x01, 0xAF, 0x08}));
        append_vec(hevc_s, lp_nal({0x4C, 0x01, 0xFF, 0xFF, 0x80}));
        const auto hvcc = make_hvcc_payload(kHevcVps0, kHevcSps0, kHevcPps0);

        const fs::path hvc1_in = dir / "hvc1.mp4";
        const fs::path hvc1_out = dir / "hvc1_out.mp4";
        write_bytes(hvc1_in, make_custom_mp4("hvc1", "hvcC", hvcc, hevc_s));
        Stats st_h1;
        EXPECT(clean_file(hvc1_in, hvc1_out, cfg, &st_h1));
        EXPECT(st_h1.dup_param_saved_bytes == 12u + kHevcVps0.size() + kHevcSps0.size() + kHevcPps0.size());
        EXPECT(st_h1.filler_saved_bytes == 9u);
        EXPECT(verify_equal(hvc1_in, hvc1_out));

        const fs::path hev1_in = dir / "hev1.mp4";
        const fs::path hev1_out = dir / "hev1_out.mp4";
        write_bytes(hev1_in, make_custom_mp4("hev1", "hvcC", hvcc, hevc_s));
        Stats st_h2;
        EXPECT(clean_file(hev1_in, hev1_out, cfg, &st_h2));
        EXPECT(st_h2.dup_param_saved_bytes == 0u);
        EXPECT(st_h2.filler_saved_bytes == 9u);
        EXPECT(verify_equal(hev1_in, hev1_out));

        const std::vector<uint8_t> av1c = {0x81, 0x04, 0x0C, 0x00};
        const std::vector<uint8_t> av1_s = {
            0x12, 0x00,
            0x0A, 0x83, 0x80, 0x00, 1, 2, 3,
            0x7A, 0x04, 0, 0, 0, 0
        };
        const fs::path av1_in = dir / "av1.mp4";
        const fs::path av1_out = dir / "av1_out.mp4";
        write_bytes(av1_in, make_custom_mp4("av01", "av1C", av1c, av1_s));
        Stats st_a1;
        EXPECT(clean_file(av1_in, av1_out, cfg, &st_a1));
        EXPECT(st_a1.av1_td_saved_bytes == 2u);
        EXPECT(st_a1.av1_leb128_saved_bytes == 2u);
        EXPECT(st_a1.filler_saved_bytes == 6u);
        EXPECT(verify_equal(av1_in, av1_out));
    }

#ifndef _WIN32
    // symlink + 0600 permissions preserved on in-place replace
    const fs::path target_p = dir / "perm_target.mp4";
    const fs::path link_p = dir / "perm_link.mp4";
    write_bytes(target_p, mp4);
    ::chmod(target_p.c_str(), 0600);
    std::error_code ec;
    fs::remove(link_p, ec);
    fs::create_symlink(target_p, link_p, ec);
    EXPECT(!ec);
    EXPECT(clean_file(link_p, link_p, cfg));
    EXPECT(fs::is_symlink(link_p));
    struct stat sb{};
    EXPECT(::stat(target_p.c_str(), &sb) == 0 && (sb.st_mode & 0777) == 0600);
#endif
}

// ============================================================================
// Suite 5: fMP4 defragmentation (v0/v1 trun, ctts, stss, elst segment_duration=0, multi-track)
// ============================================================================
void test_fmp4_defrag(const fs::path& dir) {
    const std::vector<uint8_t> aud = {0x09, 0x10};
    const std::vector<uint8_t> filler = {0x0C, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80};
    const std::vector<uint8_t> idr = {0x65, 0x88, 0x84, 0x21, 0xA0, 0x55};
    const std::vector<uint8_t> pframe = {0x41, 0x9A, 0x11, 0x22, 0x33};
    const std::vector<uint8_t> bframe = {0x01, 0x9E, 0x44, 0x55, 0x66};

    std::vector<uint8_t> v0, v1, v2, v3;
    append_vec(v0, lp_nal(aud)); append_vec(v0, lp_nal(kH264Sps0)); append_vec(v0, lp_nal(kH264Pps0));
    append_vec(v0, lp_nal(idr)); append_vec(v0, lp_nal(filler));
    append_vec(v1, lp_nal(aud)); append_vec(v1, lp_nal(pframe)); append_vec(v1, lp_nal(filler));
    append_vec(v2, lp_nal(aud)); append_vec(v2, lp_nal(bframe));
    append_vec(v3, lp_nal(aud)); append_vec(v3, lp_nal(idr)); append_vec(v3, lp_nal(filler));

    const std::vector<uint8_t> a0 = {0x21, 0x10, 0x05, 0x06, 0x07, 0x08};
    const std::vector<uint8_t> a1 = {0x21, 0x10, 0x09, 0x0A, 0x0B, 0x0C};

    // build empty_moov with video track (id=1, elst segment_duration=0, media_time=512) + audio track (id=2)
    auto empty_stbl = [](const std::vector<uint8_t>& stsd) {
        std::vector<uint8_t> stbl_p;
        append_vec(stbl_p, stsd);
        append_vec(stbl_p, make_box("stts", std::vector<uint8_t>(8, 0)));
        append_vec(stbl_p, make_box("stsc", std::vector<uint8_t>(8, 0)));
        append_vec(stbl_p, make_box("stsz", std::vector<uint8_t>(12, 0)));
        append_vec(stbl_p, make_box("stco", std::vector<uint8_t>(8, 0)));
        return make_box("stbl", stbl_p);
    };

    std::vector<uint8_t> elst_p;
    append_be32(elst_p, 0u);
    append_be32(elst_p, 1u);
    append_be32(elst_p, 0u);      // indefinite segment_duration = 0
    append_be32(elst_p, 512u);    // media_time = 512
    append_be32(elst_p, 0x00010000u);

    std::vector<uint8_t> trak1_p;
    append_vec(trak1_p, make_tkhd(1u, 0u));
    append_vec(trak1_p, make_box("edts", make_box("elst", elst_p)));
    {
        std::vector<uint8_t> minf_p;
        append_vec(minf_p, make_box("vmhd", std::vector<uint8_t>(12, 0)));
        append_vec(minf_p, make_dinf(true));
        append_vec(minf_p, empty_stbl(make_visual_stsd("avc1", "avcC", make_avcc_payload(kH264Sps0, kH264Pps0))));
        std::vector<uint8_t> mdia_p;
        append_vec(mdia_p, make_mdhd(15360u, 0u));
        append_vec(mdia_p, make_hdlr("vide"));
        append_vec(mdia_p, make_box("minf", minf_p));
        append_vec(trak1_p, make_box("mdia", mdia_p));
    }

    std::vector<uint8_t> trak2_p;
    append_vec(trak2_p, make_tkhd(2u, 0u));
    {
        std::vector<uint8_t> minf_p;
        append_vec(minf_p, make_box("smhd", std::vector<uint8_t>(8, 0)));
        append_vec(minf_p, make_dinf(true));
        append_vec(minf_p, empty_stbl(make_sound_stsd("mp4a")));
        std::vector<uint8_t> mdia_p;
        append_vec(mdia_p, make_mdhd(48000u, 0u));
        append_vec(mdia_p, make_hdlr("soun"));
        append_vec(mdia_p, make_box("minf", minf_p));
        append_vec(trak2_p, make_box("mdia", mdia_p));
    }

    auto make_trex = [](uint32_t tid, uint32_t def_dur, uint32_t def_flags) {
        std::vector<uint8_t> p;
        append_be32(p, 0u);
        append_be32(p, tid);
        append_be32(p, 1u);
        append_be32(p, def_dur);
        append_be32(p, 0u);
        append_be32(p, def_flags);
        return make_box("trex", p);
    };
    std::vector<uint8_t> mvex_p;
    append_vec(mvex_p, make_trex(1u, 512u, 0x01010000u)); // default non-sync
    append_vec(mvex_p, make_trex(2u, 1024u, 0x02000000u)); // default sync

    std::vector<uint8_t> moov_p;
    append_vec(moov_p, make_mvhd(48000u, 0u));
    append_vec(moov_p, make_box("trak", trak1_p));
    append_vec(moov_p, make_box("trak", trak2_p));
    append_vec(moov_p, make_box("mvex", mvex_p));
    append_vec(moov_p, make_box("udta", make_box("name", {'t','e','s','t'})));

    auto build_frag = [](uint32_t seq, uint64_t v_tfdt, uint64_t a_tfdt,
                         const std::vector<std::vector<uint8_t>>& vsamps,
                         const std::vector<int32_t>& vcts,
                         const std::vector<uint32_t>& vflags,
                         const std::vector<std::vector<uint8_t>>& asamps) {
        std::vector<uint8_t> mdat_p;
        for (const auto& s : vsamps) append_vec(mdat_p, s);
        const std::size_t audio_rel = mdat_p.size();
        for (const auto& s : asamps) append_vec(mdat_p, s);

        auto build_moof = [&](int32_t v_data_off, int32_t a_data_off) {
            std::vector<uint8_t> mfhd_p;
            append_be32(mfhd_p, 0u);
            append_be32(mfhd_p, seq);

            // video traf (default-base-is-moof = 0x020000)
            std::vector<uint8_t> tfhd1_p;
            append_be32(tfhd1_p, 0x020000u);
            append_be32(tfhd1_p, 1u);
            std::vector<uint8_t> tfdt1_p;
            append_be32(tfdt1_p, 0x01000000u);
            append_be64(tfdt1_p, v_tfdt);
            std::vector<uint8_t> trun1_p;
            // v=1 (signed cts), flags: data_offset(1) | size(0x200) | flags(0x400) | cts(0x800)
            append_be32(trun1_p, 0x01000E01u);
            append_be32(trun1_p, static_cast<uint32_t>(vsamps.size()));
            append_be32(trun1_p, static_cast<uint32_t>(v_data_off));
            for (std::size_t i = 0; i < vsamps.size(); ++i) {
                append_be32(trun1_p, static_cast<uint32_t>(vsamps[i].size()));
                append_be32(trun1_p, vflags[i]);
                append_be32(trun1_p, static_cast<uint32_t>(vcts[i]));
            }
            std::vector<uint8_t> traf1_p;
            append_vec(traf1_p, make_box("tfhd", tfhd1_p));
            append_vec(traf1_p, make_box("tfdt", tfdt1_p));
            append_vec(traf1_p, make_box("trun", trun1_p));

            // audio traf
            std::vector<uint8_t> tfhd2_p;
            append_be32(tfhd2_p, 0x020000u);
            append_be32(tfhd2_p, 2u);
            std::vector<uint8_t> tfdt2_p;
            append_be32(tfdt2_p, 0x01000000u);
            append_be64(tfdt2_p, a_tfdt);
            std::vector<uint8_t> trun2_p;
            append_be32(trun2_p, 0x00000201u);
            append_be32(trun2_p, static_cast<uint32_t>(asamps.size()));
            append_be32(trun2_p, static_cast<uint32_t>(a_data_off));
            for (const auto& s : asamps) append_be32(trun2_p, static_cast<uint32_t>(s.size()));
            std::vector<uint8_t> traf2_p;
            append_vec(traf2_p, make_box("tfhd", tfhd2_p));
            append_vec(traf2_p, make_box("tfdt", tfdt2_p));
            append_vec(traf2_p, make_box("trun", trun2_p));

            std::vector<uint8_t> moof_p;
            append_vec(moof_p, make_box("mfhd", mfhd_p));
            append_vec(moof_p, make_box("traf", traf1_p));
            append_vec(moof_p, make_box("traf", traf2_p));
            return make_box("moof", moof_p);
        };

        const auto dummy = build_moof(0, 0);
        const int32_t v_off = static_cast<int32_t>(dummy.size() + 8u);
        const int32_t a_off = static_cast<int32_t>(dummy.size() + 8u + audio_rel);
        std::vector<uint8_t> frag;
        append_vec(frag, make_box("sidx", std::vector<uint8_t>(44, 0)));
        append_vec(frag, build_moof(v_off, a_off));
        append_vec(frag, make_box("mdat", mdat_p));
        return frag;
    };

    std::vector<uint8_t> fmp4;
    append_vec(fmp4, make_ftyp());
    append_vec(fmp4, make_box("moov", moov_p));
    append_vec(fmp4, build_frag(1, 0, 0, {v0, v1, v2}, {512, 1024, -512}, {0x02000000u, 0x01010000u, 0x01010000u}, {a0}));
    append_vec(fmp4, build_frag(2, 1536, 1024, {v3}, {512}, {0x02000000u}, {a1}));
    append_vec(fmp4, make_box("mfra", std::vector<uint8_t>(64, 0)));

    const fs::path in_p = dir / "frag.mp4";
    const fs::path out_p = dir / "defrag.mp4";
    const fs::path out2_p = dir / "defrag2.mp4";
    write_bytes(in_p, fmp4);

    Config cfg;
    Stats st;
    EXPECT(clean_file(in_p, out_p, cfg, &st));
    EXPECT(st.mp4_fragments_merged == 2u);
    EXPECT(st.output_bytes < st.input_bytes);
    EXPECT(st.filler_saved_bytes == 3u * (4u + filler.size()));
    EXPECT(st.aud_saved_bytes == 4u * (4u + aud.size()));
    EXPECT(verify_equal(in_p, out_p));

    // idempotence on defragmented output
    EXPECT(clean_file(out_p, out2_p, cfg));
    EXPECT(read_bytes(out_p) == read_bytes(out2_p));

    // --no-defragment refuses fMP4 cleanly leaving file untouched
    Config no_df = cfg;
    no_df.defragment_mp4 = false;
    no_df.on_message = [](MessageLevel, std::string_view) {};
    EXPECT(!clean_file(in_p, dir / "should_not_exist.mp4", no_df));
    EXPECT(!fs::exists(dir / "should_not_exist.mp4"));

    // positive-CTS fMP4 without elst: mdhd & tkhd duration must cover max_pts_end (Apple AVFoundation)
    {
        std::vector<uint8_t> trak_no_elst_p;
        append_vec(trak_no_elst_p, make_tkhd(1u, 0u));
        {
            std::vector<uint8_t> minf_p;
            append_vec(minf_p, make_box("vmhd", std::vector<uint8_t>(12, 0)));
            append_vec(minf_p, make_dinf(true));
            append_vec(minf_p, empty_stbl(make_visual_stsd("avc1", "avcC", make_avcc_payload(kH264Sps0, kH264Pps0))));
            std::vector<uint8_t> mdia_p;
            append_vec(mdia_p, make_mdhd(15360u, 0u));
            append_vec(mdia_p, make_hdlr("vide"));
            append_vec(mdia_p, make_box("minf", minf_p));
            append_vec(trak_no_elst_p, make_box("mdia", mdia_p));
        }
        std::vector<uint8_t> moov_ne;
        append_vec(moov_ne, make_mvhd(48000u, 0u));
        append_vec(moov_ne, make_box("trak", trak_no_elst_p));
        append_vec(moov_ne, make_box("mvex", make_trex(1u, 512u, 0x01010000u)));

        std::vector<uint8_t> mdat_ne;
        append_vec(mdat_ne, v0);
        append_vec(mdat_ne, v1);
        auto make_v0_moof = [&](int32_t data_off) {
            std::vector<uint8_t> mfhd_p;
            append_be32(mfhd_p, 0u);
            append_be32(mfhd_p, 1u);
            std::vector<uint8_t> tfhd_p;
            append_be32(tfhd_p, 0x020000u);
            append_be32(tfhd_p, 1u);
            std::vector<uint8_t> trun_p;
            append_be32(trun_p, 0x00000E01u); // v=0 (unsigned positive cts)
            append_be32(trun_p, 2u);
            append_be32(trun_p, static_cast<uint32_t>(data_off));
            append_be32(trun_p, static_cast<uint32_t>(v0.size()));
            append_be32(trun_p, 0x02000000u);
            append_be32(trun_p, 1024u); // positive CTS +1024
            append_be32(trun_p, static_cast<uint32_t>(v1.size()));
            append_be32(trun_p, 0x01010000u);
            append_be32(trun_p, 1024u); // ends at dts(512)+cts(1024)+dur(512)=2048 > expected_dts(1024)
            std::vector<uint8_t> traf_p;
            append_vec(traf_p, make_box("tfhd", tfhd_p));
            append_vec(traf_p, make_box("trun", trun_p));
            std::vector<uint8_t> mp;
            append_vec(mp, make_box("mfhd", mfhd_p));
            append_vec(mp, make_box("traf", traf_p));
            return make_box("moof", mp);
        };
        const auto m0 = make_v0_moof(0);
        std::vector<uint8_t> pos_fmp4;
        append_vec(pos_fmp4, make_ftyp());
        append_vec(pos_fmp4, make_box("moov", moov_ne));
        append_vec(pos_fmp4, make_box("sidx", std::vector<uint8_t>(64, 0)));
        append_vec(pos_fmp4, make_v0_moof(static_cast<int32_t>(m0.size() + 8u)));
        append_vec(pos_fmp4, make_box("mdat", mdat_ne));

        const fs::path p_in = dir / "pos_cts_fmp4.mp4";
        const fs::path p_out = dir / "pos_cts_defrag.mp4";
        write_bytes(p_in, pos_fmp4);
        Stats st_p;
        EXPECT(clean_file(p_in, p_out, cfg, &st_p));
        EXPECT(st_p.mp4_fragments_merged == 1u);
        EXPECT(verify_equal(p_in, p_out));
    }

    // discontinuous tfdt gap must be refused cleanly
    std::vector<uint8_t> bad_tfdt;
    append_vec(bad_tfdt, make_ftyp());
    append_vec(bad_tfdt, make_box("moov", moov_p));
    append_vec(bad_tfdt, build_frag(1, 0, 0, {v0}, {0}, {0x02000000u}, {a0}));
    append_vec(bad_tfdt, build_frag(2, 9999, 1024, {v3}, {0}, {0x02000000u}, {a1})); // gap in video tfdt!
    const fs::path bad_p = dir / "bad_tfdt.mp4";
    write_bytes(bad_p, bad_tfdt);
    Config quiet = cfg;
    quiet.on_message = [](MessageLevel, std::string_view) {};
    EXPECT(!clean_file(bad_p, dir / "bad_tfdt_out.mp4", quiet));
}

// ============================================================================
// Suite 6: ISOBMFF safety refusals (iloc incl. QT zero-terminated udta, DRM, hint, external dref)
// ============================================================================
void test_isobmff_refusals(const fs::path& dir) {
    Config quiet;
    quiet.on_message = [](MessageLevel, std::string_view) {};
    const std::vector<uint8_t> idr = lp_nal({0x65, 0x88, 0x84, 0x21});

    // 1. iloc inside QuickTime 4-byte zero-terminated udta
    {
        std::vector<uint8_t> meta_p(4, 0);
        append_vec(meta_p, make_box("iloc", std::vector<uint8_t>(16, 0)));
        std::vector<uint8_t> udta_p = make_box("meta", meta_p);
        udta_p.insert(udta_p.end(), 4, 0u); // QuickTime zero terminator!
        const auto udta = make_box("udta", udta_p);
        const auto mp4 = make_synthetic_mp4({idr}, true, 64, 0, 0, 0, false, false, false, &udta);
        const fs::path p = dir / "iloc_qt_udta.mp4";
        write_bytes(p, mp4);
        EXPECT(!clean_file(p, dir / "iloc_out.mp4", quiet));
        EXPECT(read_bytes(p) == mp4);
    }

    // 2. DRM pssh box in moov
    {
        const auto pssh = make_box("pssh", std::vector<uint8_t>(32, 0));
        const auto mp4 = make_synthetic_mp4({idr}, true, 64, 0, 0, 0, false, false, false, &pssh);
        const fs::path p = dir / "drm_pssh.mp4";
        write_bytes(p, mp4);
        EXPECT(!clean_file(p, dir / "drm_out.mp4", quiet));
    }

    // 3. hint track
    {
        std::vector<uint8_t> stbl_p;
        append_vec(stbl_p, make_sound_stsd("rtp "));
        append_vec(stbl_p, make_box("stts", std::vector<uint8_t>(8, 0)));
        append_vec(stbl_p, make_box("stsc", std::vector<uint8_t>(8, 0)));
        append_vec(stbl_p, make_box("stsz", std::vector<uint8_t>(12, 0)));
        append_vec(stbl_p, make_box("stco", std::vector<uint8_t>(8, 0)));
        std::vector<uint8_t> minf_p;
        append_vec(minf_p, make_dinf(true));
        append_vec(minf_p, make_box("stbl", stbl_p));
        std::vector<uint8_t> mdia_p;
        append_vec(mdia_p, make_mdhd(90000u, 0u));
        append_vec(mdia_p, make_hdlr("hint"));
        append_vec(mdia_p, make_box("minf", minf_p));
        std::vector<uint8_t> trak_p;
        append_vec(trak_p, make_tkhd(2u, 0u));
        append_vec(trak_p, make_box("mdia", mdia_p));
        const auto hint_trak = make_box("trak", trak_p);
        const auto mp4 = make_synthetic_mp4({idr}, true, 64, 0, 0, 0, false, false, false, &hint_trak);
        const fs::path p = dir / "hint.mp4";
        write_bytes(p, mp4);
        EXPECT(!clean_file(p, dir / "hint_out.mp4", quiet));
    }

    // 4. external dref
    {
        std::vector<uint8_t> stbl_p;
        append_vec(stbl_p, make_sound_stsd("mp4a"));
        append_vec(stbl_p, make_box("stts", std::vector<uint8_t>(8, 0)));
        append_vec(stbl_p, make_box("stsc", std::vector<uint8_t>(8, 0)));
        append_vec(stbl_p, make_box("stsz", std::vector<uint8_t>(12, 0)));
        append_vec(stbl_p, make_box("stco", std::vector<uint8_t>(8, 0)));
        std::vector<uint8_t> minf_p;
        append_vec(minf_p, make_dinf(false));
        append_vec(minf_p, make_box("stbl", stbl_p));
        std::vector<uint8_t> mdia_p;
        append_vec(mdia_p, make_mdhd(48000u, 0u));
        append_vec(mdia_p, make_hdlr("soun"));
        append_vec(mdia_p, make_box("minf", minf_p));
        std::vector<uint8_t> trak_p;
        append_vec(trak_p, make_tkhd(2u, 0u));
        append_vec(trak_p, make_box("mdia", mdia_p));
        const auto ext_trak = make_box("trak", trak_p);
        const auto mp4 = make_synthetic_mp4({idr}, true, 64, 0, 0, 0, false, false, false, &ext_trak);
        const fs::path p = dir / "ext_dref.mp4";
        write_bytes(p, mp4);
        EXPECT(!clean_file(p, dir / "ext_dref_out.mp4", quiet));
    }

    // 5. truncated file
    {
        const fs::path p = dir / "trunc.mp4";
        write_bytes(p, {0, 0, 0, 24, 'f', 't', 'y', 'p', 'i', 's', 'o', 'm'});
        EXPECT(!clean_file(p, dir / "trunc_out.mp4", quiet));
    }
}

// ============================================================================
// Suite 7: Annex-B H.264 & HEVC detection, cleaning, verification
// ============================================================================
void test_annexb(const fs::path& dir) {
    const std::vector<uint8_t> sc4 = {0, 0, 0, 1};
    const std::vector<uint8_t> sc3 = {0, 0, 1};

    // H.264 Annex-B
    std::vector<uint8_t> h264;
    append_vec(h264, sc4); append_vec(h264, {0x09, 0x10}); // AUD
    append_vec(h264, sc4); append_vec(h264, kH264Sps0);
    append_vec(h264, sc4); append_vec(h264, kH264Pps0);
    append_vec(h264, sc3); append_vec(h264, {0x06, 0x05, 0x02, 0xAA, 0xBB, 0x03, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0x80});
    append_vec(h264, sc4); append_vec(h264, {0x65, 0x88, 0x84, 0x21});
    append_vec(h264, sc3); append_vec(h264, {0x0C, 0xFF, 0xFF, 0xFF, 0x80});

    const fs::path h264_in = dir / "test.h264";
    const fs::path h264_out = dir / "test_out.h264";
    const fs::path h264_aud = dir / "test_aud.h264";
    write_bytes(h264_in, h264);
    EXPECT(detect_format(h264_in) == ContainerFormat::annexb_h264);

    Config cfg;
    Stats st;
    EXPECT(clean_file(h264_in, h264_out, cfg, &st));
    EXPECT(st.filler_saved_bytes == 8u);
    EXPECT(st.sei_filler_saved_bytes == 6u);
    EXPECT(st.aud_saved_bytes == 0u); // AUD kept by default in Annex-B
    EXPECT(verify_equal(h264_in, h264_out));

    Config aud_cfg = cfg;
    aud_cfg.strip_annexb_aud = true;
    Stats st_aud;
    EXPECT(clean_file(h264_in, h264_aud, aud_cfg, &st_aud));
    EXPECT(st_aud.aud_saved_bytes == 6u);
    EXPECT(verify_equal(h264_in, h264_aud));

    // HEVC Annex-B
    std::vector<uint8_t> hevc;
    append_vec(hevc, sc4); append_vec(hevc, kHevcVps0);
    append_vec(hevc, sc4); append_vec(hevc, kHevcSps0);
    append_vec(hevc, sc4); append_vec(hevc, kHevcPps0);
    append_vec(hevc, sc3); append_vec(hevc, {0x26, 0x01, 0xAF, 0x08});
    append_vec(hevc, sc3); append_vec(hevc, {0x4C, 0x01, 0xFF, 0xFF, 0x80});
    const fs::path hevc_in = dir / "test.h265";
    const fs::path hevc_out = dir / "test_out.h265";
    write_bytes(hevc_in, hevc);
    EXPECT(detect_format(hevc_in) == ContainerFormat::annexb_hevc);
    Stats st_h;
    EXPECT(clean_file(hevc_in, hevc_out, cfg, &st_h));
    EXPECT(st_h.filler_saved_bytes == 8u);
    EXPECT(verify_equal(hevc_in, hevc_out));

    // MPEG-PS must NOT be detected as Annex-B
    const fs::path mps = dir / "mpegps.mpg";
    write_bytes(mps, {0, 0, 1, 0xBA, 0x44, 0, 4, 0, 4, 1, 0, 0, 1, 0xB3, 0x10, 0x20});
    EXPECT(detect_format(mps) == ContainerFormat::unknown);
}

// ============================================================================
// Suite 8: MPEG-TS (PID 0x1FFF stripping, TEI guard, damaged sync, M2TS refusal)
// ============================================================================
void test_mpegts(const fs::path& dir) {
    auto make_pkt = [](uint16_t pid, uint8_t fill, bool tei = false) {
        std::vector<uint8_t> p(188, fill);
        p[0] = 0x47u;
        p[1] = static_cast<uint8_t>((tei ? 0x80u : 0x00u) | ((pid >> 8u) & 0x1Fu));
        p[2] = static_cast<uint8_t>(pid & 0xFFu);
        p[3] = 0x10u; // payload only
        return p;
    };

    std::vector<uint8_t> ts;
    append_vec(ts, make_pkt(0x0000, 0x11)); // PAT
    append_vec(ts, make_pkt(0x1FFF, 0xFF)); // NULL -> strip
    append_vec(ts, make_pkt(0x1000, 0x22)); // PMT
    append_vec(ts, make_pkt(0x1FFF, 0xFF)); // NULL -> strip
    append_vec(ts, make_pkt(0x0100, 0x33)); // Video PES
    append_vec(ts, make_pkt(0x1FFF, 0xFF, true)); // TEI=1 -> MUST keep!
    append_vec(ts, make_pkt(0x0101, 0x44)); // Audio PES

    const fs::path in_p = dir / "sample.ts";
    const fs::path out_p = dir / "sample_out.ts";
    write_bytes(in_p, ts);
    EXPECT(detect_format(in_p) == ContainerFormat::mpegts);

    Config cfg;
    Stats st;
    EXPECT(clean_file(in_p, out_p, cfg, &st));
    EXPECT(st.ts_packets_total == 7u);
    EXPECT(st.ts_null_packets_stripped == 2u);
    EXPECT(st.output_bytes == 5u * 188u);
    EXPECT(verify_equal(in_p, out_p));

    // negative control: corrupt 1 byte in output -> verify_equal must fail
    auto bad = read_bytes(out_p);
    bad[10] ^= 0x01u;
    const fs::path bad_out = dir / "sample_bad.ts";
    write_bytes(bad_out, bad);
    EXPECT(!verify_equal(in_p, bad_out));

    // damaged sync byte mid-file -> refused cleanly
    auto bad_sync = ts;
    bad_sync[3 * 188] = 0x48u;
    const fs::path bad_sync_p = dir / "bad_sync.ts";
    write_bytes(bad_sync_p, bad_sync);
    Config quiet = cfg;
    quiet.on_message = [](MessageLevel, std::string_view) {};
    EXPECT(!clean_file(bad_sync_p, dir / "bad_sync_out.ts", quiet));

    // fewer than 3 non-null packets -> refused so output remains valid TS
    std::vector<uint8_t> too_few;
    append_vec(too_few, make_pkt(0x0000, 0x11));
    append_vec(too_few, make_pkt(0x1FFF, 0xFF));
    append_vec(too_few, make_pkt(0x1FFF, 0xFF));
    const fs::path few_p = dir / "few.ts";
    write_bytes(few_p, too_few);
    EXPECT(!clean_file(few_p, dir / "few_out.ts", quiet));
}

// ============================================================================
// Suite 9: Library discipline (parallel_for, owner-thread on_message, Unicode, multi-process)
// ============================================================================
void test_library_discipline(const fs::path& dir) {
    const std::vector<uint8_t> filler = {0x0C, 0xFF, 0xFF, 0xFF, 0x80};
    const std::vector<uint8_t> idr = {0x65, 0x88, 0x84, 0x21};
    std::vector<uint8_t> s;
    append_vec(s, lp_nal(idr));
    append_vec(s, lp_nal(filler));
    std::vector<std::vector<uint8_t>> samples(20, s);
    const auto mp4 = make_synthetic_mp4(samples, true, 64, 0, 0, 0, false, false);

    // Unicode path + custom off-thread parallel_for + owner-thread on_message check
    const fs::path uni_in = dir / fs::u8path("v\xC3\xAD""deo_\xE6\x97\xA5\xE6\x9C\xAC.mp4");
    const fs::path uni_out1 = dir / fs::u8path("v\xC3\xAD""deo_out1.mp4");
    const fs::path uni_outN = dir / fs::u8path("v\xC3\xAD""deo_outN.mp4");
    write_bytes(uni_in, mp4);

    const auto owner_tid = std::this_thread::get_id();
    std::atomic<bool> wrong_thread{false};
    std::atomic<std::size_t> pf_calls{0};

    Config cfg;
    cfg.on_message = [&](MessageLevel, std::string_view) {
        if (std::this_thread::get_id() != owner_tid) wrong_thread.store(true);
    };
    cfg.parallel_for = [&](std::size_t n, const std::function<void(std::size_t)>& fn) {
        pf_calls.fetch_add(1);
        std::thread t([&]() {
            for (std::size_t i = 0; i < n; ++i) fn(i);
        });
        t.join();
    };
    EXPECT(clean_file(uni_in, uni_outN, cfg));
    EXPECT(!wrong_thread.load());
    EXPECT(pf_calls.load() > 0u);

    // -t 1 byte-identical to -t 4
    Config cfg1;
    cfg1.max_threads = 1;
    EXPECT(clean_file(uni_in, uni_out1, cfg1));
    EXPECT(read_bytes(uni_out1) == read_bytes(uni_outN));

#ifndef _WIN32
    // multi-process parallel cleaning in one folder (TempFile collision stress test)
    const fs::path mp_dir = dir / "multiproc";
    fs::create_directories(mp_dir);
    constexpr int kProcs = 8;
    std::vector<pid_t> pids;
    for (int i = 0; i < kProcs; ++i) {
        const fs::path f = mp_dir / ("clip_" + std::to_string(i) + ".mp4");
        write_bytes(f, mp4);
    }
    for (int i = 0; i < kProcs; ++i) {
        const pid_t pid = ::fork();
        if (pid == 0) {
            const fs::path f = mp_dir / ("clip_" + std::to_string(i) + ".mp4");
            Config c;
            c.max_threads = 2;
            const bool ok = clean_file(f, f, c);
            std::_Exit(ok ? 0 : 1);
        }
        EXPECT(pid > 0);
        pids.push_back(pid);
    }
    for (pid_t pid : pids) {
        int status = 0;
        EXPECT(::waitpid(pid, &status, 0) == pid && WIFEXITED(status) && WEXITSTATUS(status) == 0);
    }
    const auto expected = read_bytes(uni_out1);
    for (int i = 0; i < kProcs; ++i) {
        const fs::path f = mp_dir / ("clip_" + std::to_string(i) + ".mp4");
        EXPECT(read_bytes(f) == expected);
    }
#endif
}

// ============================================================================
// Suite 10: O(N log N) complexity check (many chunks + many free boxes)
// ============================================================================
void test_scaling(const fs::path& dir) {
    constexpr std::size_t kChunks = 20000;
    constexpr std::size_t kFrees = 2000;

    std::vector<uint8_t> stts_p(16, 0);
    write_be32(stts_p.data() + 4, 1u);
    write_be32(stts_p.data() + 8, static_cast<uint32_t>(kChunks));
    write_be32(stts_p.data() + 12, 1000u);

    std::vector<uint8_t> stsc_p(20, 0);
    write_be32(stsc_p.data() + 4, 1u);
    write_be32(stsc_p.data() + 8, 1u);
    write_be32(stsc_p.data() + 12, 1u);
    write_be32(stsc_p.data() + 16, 1u);

    std::vector<uint8_t> stsz_p(12, 0);
    write_be32(stsz_p.data() + 4, 4u); // constant 4-byte audio samples
    write_be32(stsz_p.data() + 8, static_cast<uint32_t>(kChunks));

    auto build_moov = [&](uint64_t mdat_data_start) {
        std::vector<uint8_t> stco_p;
        stco_p.reserve(8u + kChunks * 4u);
        append_be32(stco_p, 0u);
        append_be32(stco_p, static_cast<uint32_t>(kChunks));
        for (std::size_t i = 0; i < kChunks; ++i) {
            append_be32(stco_p, static_cast<uint32_t>(mdat_data_start + i * 4u));
        }
        std::vector<uint8_t> stbl_p;
        append_vec(stbl_p, make_sound_stsd("mp4a"));
        append_vec(stbl_p, make_box("stts", stts_p));
        append_vec(stbl_p, make_box("stsc", stsc_p));
        append_vec(stbl_p, make_box("stsz", stsz_p));
        append_vec(stbl_p, make_box("stco", stco_p));

        std::vector<uint8_t> minf_p;
        append_vec(minf_p, make_dinf(true));
        append_vec(minf_p, make_box("stbl", stbl_p));
        std::vector<uint8_t> mdia_p;
        append_vec(mdia_p, make_mdhd(48000u, static_cast<uint32_t>(kChunks * 1000u)));
        append_vec(mdia_p, make_hdlr("soun"));
        append_vec(mdia_p, make_box("minf", minf_p));
        std::vector<uint8_t> trak_p;
        append_vec(trak_p, make_tkhd(1u, static_cast<uint32_t>(kChunks * 1000u)));
        append_vec(trak_p, make_box("mdia", mdia_p));

        std::vector<uint8_t> moov_p;
        append_vec(moov_p, make_mvhd(48000u, static_cast<uint32_t>(kChunks * 1000u)));
        for (std::size_t i = 0; i < kFrees; ++i) append_vec(moov_p, make_box("free", {}));
        append_vec(moov_p, make_box("trak", trak_p));
        return make_box("moov", moov_p);
    };

    const auto ftyp = make_ftyp();
    const auto moov0 = build_moov(0);
    const uint64_t mdat_data_start = ftyp.size() + moov0.size() + 8u;
    std::vector<uint8_t> file;
    append_vec(file, ftyp);
    append_vec(file, build_moov(mdat_data_start));
    append_vec(file, make_box("mdat", std::vector<uint8_t>(kChunks * 4u, 0x33u)));

    const fs::path in_p = dir / "scale.mp4";
    const fs::path out_p = dir / "scale_out.mp4";
    write_bytes(in_p, file);
    Stats st;
    EXPECT(clean_file(in_p, out_p, Config{}, &st));
    EXPECT(st.mp4_padding_saved_bytes == kFrees * 8u);
    EXPECT(verify_equal(in_p, out_p));
}

// ============================================================================
// Suite 11: Review data-loss regressions (Points 1-5 + independent --verify)
// ============================================================================
void test_review_dataloss_regressions(const fs::path& dir) {
    Config quiet;
    quiet.on_message = [](MessageLevel, std::string_view) {};

    // Point 1a: QuickTime compressed header (moov/cmov) must be refused, never deleting mdat
    {
        std::vector<uint8_t> cmov_file;
        append_vec(cmov_file, make_ftyp());
        append_vec(cmov_file, make_box("mdat", std::vector<uint8_t>(4096, 0x42)));
        append_vec(cmov_file, make_box("moov", make_box("cmov", std::vector<uint8_t>(64, 0x11))));
        const fs::path in_p = dir / "rev_cmov.mov";
        const fs::path out_p = dir / "rev_cmov_out.mov";
        write_bytes(in_p, cmov_file);
        EXPECT(!clean_file(in_p, out_p, quiet));
        EXPECT(!fs::exists(out_p));
        // independent --verify must reject a file whose non-zero mdat was dropped
        std::vector<uint8_t> bad_out;
        append_vec(bad_out, make_ftyp());
        append_vec(bad_out, make_box("moov", make_box("cmov", std::vector<uint8_t>(64, 0x11))));
        const fs::path bad_p = dir / "rev_cmov_bad.mov";
        write_bytes(bad_p, bad_out);
        EXPECT(!verify_equal(in_p, bad_p, quiet.on_message));
    }

    // Point 1b: moov with no trak boxes (unfinished recording) must be refused
    {
        std::vector<uint8_t> notrak;
        append_vec(notrak, make_ftyp());
        append_vec(notrak, make_box("mdat", std::vector<uint8_t>(4096, 0x37)));
        append_vec(notrak, make_box("moov", make_mvhd(44100u, 88200u)));
        const fs::path in_p = dir / "rev_notrak.mp4";
        const fs::path out_p = dir / "rev_notrak_out.mp4";
        write_bytes(in_p, notrak);
        EXPECT(!clean_file(in_p, out_p, quiet));
        EXPECT(!fs::exists(out_p));
    }

    // Point 2: QuickTime PCM audio with stsz.const_sample_size=1 (real size 4B from sowt 2ch 16-bit)
    {
        std::vector<uint8_t> sowt_p(28, 0);
        sowt_p[7] = 1; // data_ref_idx
        write_be16(sowt_p.data() + 16, 2u);  // 2 channels
        write_be16(sowt_p.data() + 18, 16u); // 16-bit -> 4 bytes/frame
        write_be32(sowt_p.data() + 24, 44100u << 16u);
        std::vector<uint8_t> stsd_p(8, 0);
        write_be32(stsd_p.data() + 4, 1u);
        append_vec(stsd_p, make_box("sowt", sowt_p));

        std::vector<uint8_t> stts_p(16, 0);
        write_be32(stts_p.data() + 4, 1u);
        write_be32(stts_p.data() + 8, 200u);
        write_be32(stts_p.data() + 12, 1u);
        std::vector<uint8_t> stsc_p(20, 0);
        write_be32(stsc_p.data() + 4, 1u);
        write_be32(stsc_p.data() + 8, 1u);
        write_be32(stsc_p.data() + 12, 100u);
        write_be32(stsc_p.data() + 16, 1u);
        std::vector<uint8_t> stsz_p(12, 0);
        write_be32(stsz_p.data() + 4, 1u);   // stsz says 1 byte/sample!
        write_be32(stsz_p.data() + 8, 200u); // 200 frames -> real size 800 bytes

        auto build_pcm = [&](uint32_t mdat_off) {
            std::vector<uint8_t> stco_p(16, 0);
            write_be32(stco_p.data() + 4, 2u);
            write_be32(stco_p.data() + 8, mdat_off);
            write_be32(stco_p.data() + 12, mdat_off + 400u);
            std::vector<uint8_t> stbl_p;
            append_vec(stbl_p, make_box("stsd", stsd_p));
            append_vec(stbl_p, make_box("stts", stts_p));
            append_vec(stbl_p, make_box("stsc", stsc_p));
            append_vec(stbl_p, make_box("stsz", stsz_p));
            append_vec(stbl_p, make_box("stco", stco_p));
            std::vector<uint8_t> minf_p;
            append_vec(minf_p, make_box("smhd", std::vector<uint8_t>(8, 0)));
            append_vec(minf_p, make_dinf(true));
            append_vec(minf_p, make_box("stbl", stbl_p));
            std::vector<uint8_t> mdia_p;
            append_vec(mdia_p, make_mdhd(44100u, 200u));
            append_vec(mdia_p, make_hdlr("soun"));
            append_vec(mdia_p, make_box("minf", minf_p));
            std::vector<uint8_t> trak_p;
            append_vec(trak_p, make_tkhd(1u, 200u));
            append_vec(trak_p, make_box("mdia", mdia_p));
            std::vector<uint8_t> moov_p;
            append_vec(moov_p, make_mvhd(44100u, 200u));
            append_vec(moov_p, make_box("trak", trak_p));
            return make_box("moov", moov_p);
        };
        // use all-zero silent PCM to prove stsd check works even for digital silence!
        const auto ftyp = make_ftyp();
        const auto wide = make_box("wide", {});
        const auto m0 = build_pcm(0);
        const uint32_t mdat_off = static_cast<uint32_t>(ftyp.size() + wide.size() + m0.size() + 8u);
        std::vector<uint8_t> pcm_mov;
        append_vec(pcm_mov, ftyp);
        append_vec(pcm_mov, wide);
        append_vec(pcm_mov, build_pcm(mdat_off));
        append_vec(pcm_mov, make_box("mdat", std::vector<uint8_t>(800, 0x00)));
        const fs::path in_p = dir / "rev_pcm_stsz1.mov";
        const fs::path out_p = dir / "rev_pcm_stsz1_out.mov";
        write_bytes(in_p, pcm_mov);
        Stats st;
        const bool ok = clean_file(in_p, out_p, quiet, &st);
        if (ok) {
            // mdat must NOT lose the 600 bytes of silent PCM!
            EXPECT(st.mp4_mdat_gap_saved_bytes == 0u);
            EXPECT(st.output_bytes >= pcm_mov.size() - 8u);
        }
    }

    // Point 3a: non-zero free/skip boxes (camera GPS/Canon metadata) must NOT be removed
    {
        const std::vector<uint8_t> idr = lp_nal({0x65, 0x88, 0x84, 0x21});
        auto mp4 = make_synthetic_mp4({idr}, true, 0, 0, 0, 0, false, false);
        // prepend a non-zero skip box right after ftyp and adjust stco
        const auto skip = make_box("skip", {'C','N','C','V','C','a','n','o','n'});
        // build directly with non-zero free box
        std::vector<uint8_t> cam;
        append_vec(cam, make_ftyp());
        append_vec(cam, skip);
        const std::size_t ftyp_sz = make_ftyp().size();
        // take moov + mdat from mp4, shifting stco by skip.size()
        std::vector<uint8_t> rest(mp4.begin() + static_cast<std::ptrdiff_t>(ftyp_sz), mp4.end());
        // find stco in rest and bump its single entry
        for (std::size_t i = 0; i + 16 <= rest.size(); ++i) {
            if (std::memcmp(rest.data() + i, "stco", 4) == 0) {
                const uint32_t old_o = read_be32(rest.data() + i + 12);
                write_be32(rest.data() + i + 12, old_o + static_cast<uint32_t>(skip.size()));
                break;
            }
        }
        append_vec(cam, rest);
        const fs::path in_p = dir / "rev_canonskip.mov";
        const fs::path out_p = dir / "rev_canonskip_out.mov";
        write_bytes(in_p, cam);
        Stats st;
        EXPECT(clean_file(in_p, out_p, quiet, &st));
        EXPECT(st.mp4_padding_saved_bytes == 0u);
        EXPECT(read_bytes(out_p) == cam);
        // independent --verify must fail if non-zero skip box was removed
        const fs::path stripped_p = dir / "rev_canonskip_bad.mov";
        write_bytes(stripped_p, mp4);
        EXPECT(!verify_equal(in_p, stripped_p, quiet.on_message));
    }

    // Point 3b: moov/'gps ' absolute-offset box must cause file to be left untouched even if zero free exists
    {
        const std::vector<uint8_t> idr = lp_nal({0x65, 0x88, 0x84, 0x21});
        const auto gps = make_box("gps ", {0,0,1,1, 0,0,0,1, 0,0,0,0x40, 0,0,0x10,0});
        const auto mp4 = make_synthetic_mp4({idr}, true, 128, 0, 0, 0, false, false, false, &gps);
        const fs::path in_p = dir / "rev_novatek_gps.mp4";
        const fs::path out_p = dir / "rev_novatek_gps_out.mp4";
        write_bytes(in_p, mp4);
        EXPECT(!clean_file(in_p, out_p, quiet));
        EXPECT(!fs::exists(out_p));
    }

    // Point 3c: non-zero mdat gap (e.g. Novatek freeGPS ) and non-zero nested free must NOT be removed
    {
        const std::vector<uint8_t> idr = lp_nal({0x65, 0x88, 0x84, 0x21});
        const auto mp4 = make_synthetic_mp4({idr, idr}, true, 0, 32, 32, 40, false, false, false, nullptr, false, 0xDEu);
        const fs::path in_p = dir / "rev_nz_gap.mp4";
        const fs::path out_p = dir / "rev_nz_gap_out.mp4";
        write_bytes(in_p, mp4);
        Stats st;
        EXPECT(clean_file(in_p, out_p, quiet, &st));
        EXPECT(st.status == Status::unchanged);
        EXPECT(st.mp4_padding_saved_bytes == 0u);
        EXPECT(st.mp4_mdat_gap_saved_bytes == 0u);
        EXPECT(read_bytes(out_p) == mp4);
        // independent --verify must reject a file whose non-zero gap was stripped
        const auto bad_stripped = make_synthetic_mp4({idr, idr}, true, 0, 32, 0, 0, false, false, false, nullptr, false, 0xDEu);
        const fs::path bad_p = dir / "rev_nz_gap_bad.mp4";
        write_bytes(bad_p, bad_stripped);
        EXPECT(!verify_equal(in_p, bad_p, quiet.on_message));
    }

    // Point 3d: macOS crash-safe screen recording stale moov + zeros inside mdat gap SHOULD be compacted
    {
        const std::vector<uint8_t> idr = lp_nal({0x65, 0x88, 0x84, 0x21});
        const auto stale_moov = make_box("moov", make_mvhd(30000u, 1000u));
        std::vector<uint8_t> mdat_p = idr;
        const std::size_t gap_start = mdat_p.size();
        append_vec(mdat_p, stale_moov);
        mdat_p.insert(mdat_p.end(), 128u, 0x00u); // alignment zeros after stale moov
        const std::size_t gap_len = mdat_p.size() - gap_start;
        const std::size_t s1_rel = mdat_p.size();
        append_vec(mdat_p, idr);

        std::vector<uint8_t> stts_p(16, 0);
        write_be32(stts_p.data() + 4, 1u); write_be32(stts_p.data() + 8, 2u); write_be32(stts_p.data() + 12, 1000u);
        std::vector<uint8_t> stsc_p(20, 0);
        write_be32(stsc_p.data() + 4, 1u); write_be32(stsc_p.data() + 8, 1u); write_be32(stsc_p.data() + 12, 1u); write_be32(stsc_p.data() + 16, 1u);
        std::vector<uint8_t> stsz_p(20, 0);
        write_be32(stsz_p.data() + 8, 2u);
        write_be32(stsz_p.data() + 12, static_cast<uint32_t>(idr.size()));
        write_be32(stsz_p.data() + 16, static_cast<uint32_t>(idr.size()));

        auto build_sr = [&](uint32_t mdat_off) {
            std::vector<uint8_t> stco_p(16, 0);
            write_be32(stco_p.data() + 4, 2u);
            write_be32(stco_p.data() + 8, mdat_off);
            write_be32(stco_p.data() + 12, mdat_off + static_cast<uint32_t>(s1_rel));
            std::vector<uint8_t> stbl_p;
            append_vec(stbl_p, make_visual_stsd("avc1", "avcC", make_avcc_payload(kH264Sps0, kH264Pps0)));
            append_vec(stbl_p, make_box("stts", stts_p));
            append_vec(stbl_p, make_box("stsc", stsc_p));
            append_vec(stbl_p, make_box("stsz", stsz_p));
            append_vec(stbl_p, make_box("stco", stco_p));
            std::vector<uint8_t> minf_p;
            append_vec(minf_p, make_box("vmhd", std::vector<uint8_t>(12, 0)));
            append_vec(minf_p, make_dinf(true));
            append_vec(minf_p, make_box("stbl", stbl_p));
            std::vector<uint8_t> mdia_p;
            append_vec(mdia_p, make_mdhd(30000u, 2000u));
            append_vec(mdia_p, make_hdlr("vide"));
            append_vec(mdia_p, make_box("minf", minf_p));
            std::vector<uint8_t> trak_p;
            append_vec(trak_p, make_tkhd(1u, 2000u));
            append_vec(trak_p, make_box("mdia", mdia_p));
            std::vector<uint8_t> moov_p;
            append_vec(moov_p, make_mvhd(30000u, 2000u));
            append_vec(moov_p, make_box("trak", trak_p));
            return make_box("moov", moov_p);
        };
        const auto ftyp = make_ftyp();
        const auto m0 = build_sr(0);
        std::vector<uint8_t> sr;
        append_vec(sr, ftyp);
        append_vec(sr, build_sr(static_cast<uint32_t>(ftyp.size() + m0.size() + 8u)));
        append_vec(sr, make_box("mdat", mdat_p));

        const fs::path in_p = dir / "rev_stale_moov_gap.mov";
        const fs::path out_p = dir / "rev_stale_moov_gap_out.mov";
        write_bytes(in_p, sr);
        Stats st;
        EXPECT(clean_file(in_p, out_p, quiet, &st));
        EXPECT(st.status == Status::ok);
        EXPECT(st.mp4_mdat_gap_saved_bytes == gap_len);
        EXPECT(verify_equal(in_p, out_p, quiet.on_message));
    }

    // Point 4: fragmented MP4 with explicit non-zero elst shorter than defragmented media must not truncate
    {
        std::vector<uint8_t> s_a = {0x21, 0x10, 0x05, 0x06};
        // initial moov has 2 samples (dur=2048 -> 2048 in mvhd), elst covers 2048, moof adds 2 more (total 4096)
        std::vector<uint8_t> elst_p;
        append_be32(elst_p, 0u);
        append_be32(elst_p, 1u);
        append_be32(elst_p, 2048u); // explicit non-zero duration covering only initial moov!
        append_be32(elst_p, 0u);
        append_be32(elst_p, 0x00010000u);

        std::vector<uint8_t> stts_p(16, 0);
        write_be32(stts_p.data() + 4, 1u); write_be32(stts_p.data() + 8, 2u); write_be32(stts_p.data() + 12, 1024u);
        std::vector<uint8_t> stsc_p(20, 0);
        write_be32(stsc_p.data() + 4, 1u); write_be32(stsc_p.data() + 8, 1u); write_be32(stsc_p.data() + 12, 2u); write_be32(stsc_p.data() + 16, 1u);
        std::vector<uint8_t> stsz_p(20, 0);
        write_be32(stsz_p.data() + 8, 2u); write_be32(stsz_p.data() + 12, 4u); write_be32(stsz_p.data() + 16, 4u);

        auto build_moov_3g2 = [&](uint32_t mdat1_data_off) {
            std::vector<uint8_t> stco_p(12, 0);
            write_be32(stco_p.data() + 4, 1u); write_be32(stco_p.data() + 8, mdat1_data_off);
            std::vector<uint8_t> stbl_p;
            append_vec(stbl_p, make_sound_stsd("mp4a"));
            append_vec(stbl_p, make_box("stts", stts_p));
            append_vec(stbl_p, make_box("stsc", stsc_p));
            append_vec(stbl_p, make_box("stsz", stsz_p));
            append_vec(stbl_p, make_box("stco", stco_p));
            std::vector<uint8_t> minf_p;
            append_vec(minf_p, make_box("smhd", std::vector<uint8_t>(8, 0)));
            append_vec(minf_p, make_dinf(true));
            append_vec(minf_p, make_box("stbl", stbl_p));
            std::vector<uint8_t> mdia_p;
            append_vec(mdia_p, make_mdhd(48000u, 2048u));
            append_vec(mdia_p, make_hdlr("soun"));
            append_vec(mdia_p, make_box("minf", minf_p));
            std::vector<uint8_t> trak_p;
            append_vec(trak_p, make_tkhd(1u, 2048u));
            append_vec(trak_p, make_box("edts", make_box("elst", elst_p)));
            append_vec(trak_p, make_box("mdia", mdia_p));
            std::vector<uint8_t> trex_p;
            append_be32(trex_p, 0u); append_be32(trex_p, 1u); append_be32(trex_p, 1u);
            append_be32(trex_p, 1024u); append_be32(trex_p, 4u); append_be32(trex_p, 0x02000000u);
            std::vector<uint8_t> mehd_p;
            append_be32(mehd_p, 0u); append_be32(mehd_p, 4096u);
            std::vector<uint8_t> mvex_p;
            append_vec(mvex_p, make_box("mehd", mehd_p));
            append_vec(mvex_p, make_box("trex", trex_p));
            std::vector<uint8_t> moov_p;
            append_vec(moov_p, make_mvhd(48000u, 2048u));
            append_vec(moov_p, make_box("trak", trak_p));
            append_vec(moov_p, make_box("mvex", mvex_p));
            return make_box("moov", moov_p);
        };
        const auto ftyp = make_ftyp();
        const auto m0 = build_moov_3g2(0);
        const uint32_t mdat1_off = static_cast<uint32_t>(ftyp.size() + m0.size() + 8u);
        std::vector<uint8_t> mdat1_p;
        append_vec(mdat1_p, s_a); append_vec(mdat1_p, s_a);

        auto build_moof = [&](int32_t data_off) {
            std::vector<uint8_t> mfhd_p; append_be32(mfhd_p, 0u); append_be32(mfhd_p, 1u);
            std::vector<uint8_t> tfhd_p; append_be32(tfhd_p, 0x020000u); append_be32(tfhd_p, 1u);
            std::vector<uint8_t> trun_p; append_be32(trun_p, 0x00000001u); append_be32(trun_p, 2u); append_be32(trun_p, static_cast<uint32_t>(data_off));
            std::vector<uint8_t> traf_p;
            append_vec(traf_p, make_box("tfhd", tfhd_p));
            append_vec(traf_p, make_box("trun", trun_p));
            std::vector<uint8_t> mp;
            append_vec(mp, make_box("mfhd", mfhd_p));
            append_vec(mp, make_box("traf", traf_p));
            return make_box("moof", mp);
        };
        const auto mf0 = build_moof(0);
        std::vector<uint8_t> f3g2;
        append_vec(f3g2, ftyp);
        append_vec(f3g2, build_moov_3g2(mdat1_off));
        append_vec(f3g2, make_box("mdat", mdat1_p));
        append_vec(f3g2, build_moof(static_cast<int32_t>(mf0.size() + 8u)));
        append_vec(f3g2, make_box("mdat", mdat1_p));

        const fs::path in_p = dir / "rev_short_elst.3g2";
        const fs::path out_p = dir / "rev_short_elst_out.3g2";
        write_bytes(in_p, f3g2);
        EXPECT(!clean_file(in_p, out_p, quiet));
        EXPECT(!fs::exists(out_p));
    }

    // Point 5: unparseable sample (2 trailing bytes) with param set change must halt dup PS stripping
    {
        const std::vector<uint8_t> idr = {0x65, 0x88, 0x84, 0x21, 0xA0};
        const std::vector<uint8_t> non_idr = {0x41, 0x9A, 0x22, 0x33};
        std::vector<uint8_t> s0, s1_trail, s2_back;
        append_vec(s0, lp_nal(kH264Sps0)); append_vec(s0, lp_nal(kH264Pps0)); append_vec(s0, lp_nal(idr));
        append_vec(s1_trail, lp_nal(kH264Sps1)); append_vec(s1_trail, lp_nal(non_idr));
        s1_trail.push_back(0x00); s1_trail.push_back(0x00); // 2 trailing bytes -> fails strict NAL parse!
        append_vec(s2_back, lp_nal(kH264Sps0)); append_vec(s2_back, lp_nal(kH264Pps0)); append_vec(s2_back, lp_nal(idr));

        const auto mp4 = make_synthetic_mp4({s0, s1_trail, s2_back}, true, 0, 0, 0, 0, false, false);
        const fs::path in_p = dir / "rev_ps_trail.mp4";
        const fs::path out_p = dir / "rev_ps_trail_out.mp4";
        write_bytes(in_p, mp4);
        Stats st;
        EXPECT(clean_file(in_p, out_p, quiet, &st));
        // ONLY s0's SPS0+PPS0 may be stripped; s2_back's switch-back SPS0+PPS0 MUST be kept!
        EXPECT(st.dup_param_saved_bytes == (4u + kH264Sps0.size()) + (4u + kH264Pps0.size()));
        EXPECT(verify_equal(in_p, out_p, quiet.on_message));

        // direct check of sample_has_non_config_param_set on unparseable sample
        EXPECT(sample_has_non_config_param_set(s1_trail.data(), s1_trail.size(),
                                               VideoCodec::h264, 4, {kH264Sps0, kH264Pps0}));
    }
}

// ============================================================================
// Suite 12: Review container, safety, and CLI regressions (Points 6-11 + R1)
// ============================================================================
void test_review_container_regressions(const fs::path& dir) {
    Config quiet;
    quiet.on_message = [](MessageLevel, std::string_view) {};

    // Point 6: fMP4 with non-zero mdat gaps refused, and zero mdat gaps respected by --no-compact-mdat
    {
        auto make_gap_fmp4 = [&](uint8_t gap_byte) {
            std::vector<uint8_t> stbl_p;
            append_vec(stbl_p, make_sound_stsd("mp4a"));
            append_vec(stbl_p, make_box("stts", std::vector<uint8_t>(8, 0)));
            append_vec(stbl_p, make_box("stsc", std::vector<uint8_t>(8, 0)));
            append_vec(stbl_p, make_box("stsz", std::vector<uint8_t>(12, 0)));
            append_vec(stbl_p, make_box("stco", std::vector<uint8_t>(8, 0)));
            std::vector<uint8_t> minf_p;
            append_vec(minf_p, make_box("smhd", std::vector<uint8_t>(8, 0)));
            append_vec(minf_p, make_dinf(true));
            append_vec(minf_p, make_box("stbl", stbl_p));
            std::vector<uint8_t> mdia_p;
            append_vec(mdia_p, make_mdhd(48000u, 0u));
            append_vec(mdia_p, make_hdlr("soun"));
            append_vec(mdia_p, make_box("minf", minf_p));
            std::vector<uint8_t> trak_p;
            append_vec(trak_p, make_tkhd(1u, 0u));
            append_vec(trak_p, make_box("mdia", mdia_p));
            std::vector<uint8_t> trex_p;
            append_be32(trex_p, 0u); append_be32(trex_p, 1u); append_be32(trex_p, 1u);
            append_be32(trex_p, 1024u); append_be32(trex_p, 8u); append_be32(trex_p, 0x02000000u);
            std::vector<uint8_t> moov_p;
            append_vec(moov_p, make_mvhd(48000u, 0u));
            append_vec(moov_p, make_box("trak", trak_p));
            append_vec(moov_p, make_box("mvex", make_box("trex", trex_p)));

            auto build_moof = [&](uint32_t seq, uint64_t tfdt, int32_t data_off) {
                std::vector<uint8_t> mfhd_p; append_be32(mfhd_p, 0u); append_be32(mfhd_p, seq);
                std::vector<uint8_t> tfhd_p; append_be32(tfhd_p, 0x020000u); append_be32(tfhd_p, 1u);
                std::vector<uint8_t> tfdt_p; append_be32(tfdt_p, 0x01000000u); append_be64(tfdt_p, tfdt);
                std::vector<uint8_t> trun_p; append_be32(trun_p, 0x00000001u); append_be32(trun_p, 2u); append_be32(trun_p, static_cast<uint32_t>(data_off));
                std::vector<uint8_t> traf_p;
                append_vec(traf_p, make_box("tfhd", tfhd_p));
                append_vec(traf_p, make_box("tfdt", tfdt_p));
                append_vec(traf_p, make_box("trun", trun_p));
                std::vector<uint8_t> mp;
                append_vec(mp, make_box("mfhd", mfhd_p));
                append_vec(mp, make_box("traf", traf_p));
                return make_box("moof", mp);
            };
            const auto mf0 = build_moof(1, 0, 0);
            std::vector<uint8_t> mdat_p(16, 0x22);
            mdat_p.insert(mdat_p.end(), 256, gap_byte); // trailing gap in each fragment mdat
            std::vector<uint8_t> out;
            append_vec(out, make_ftyp());
            append_vec(out, make_box("moov", moov_p));
            for (uint32_t f = 0; f < 3u; ++f) {
                append_vec(out, make_box("sidx", std::vector<uint8_t>(44, 0)));
                append_vec(out, build_moof(f + 1u, static_cast<uint64_t>(f) * 2048u, static_cast<int32_t>(mf0.size() + 8u)));
                append_vec(out, make_box("mdat", mdat_p));
            }
            return out;
        };

        // non-zero gap ('x') in fMP4 must be refused
        const fs::path nz_p = dir / "rev_fmp4_nzgap.mp4";
        write_bytes(nz_p, make_gap_fmp4('x'));
        EXPECT(!clean_file(nz_p, dir / "rev_fmp4_nzgap_out.mp4", quiet));

        // all-zero gap in fMP4 with --no-compact-mdat must NOT drop the 768 gap bytes
        const fs::path z_p = dir / "rev_fmp4_zgap.mp4";
        const fs::path z_out_nc = dir / "rev_fmp4_zgap_nc.mp4";
        const fs::path z_out_c = dir / "rev_fmp4_zgap_c.mp4";
        write_bytes(z_p, make_gap_fmp4(0x00));
        Config no_cmp = quiet;
        no_cmp.compact_mdat_gaps = false;
        Stats st_nc, st_c;
        EXPECT(clean_file(z_p, z_out_c, quiet, &st_c));
        EXPECT(st_c.mp4_mdat_gap_saved_bytes == 768u);
        EXPECT(clean_file(z_p, z_out_nc, no_cmp, &st_nc));
        EXPECT(st_nc.mp4_mdat_gap_saved_bytes == 0u);
        EXPECT(st_nc.output_bytes >= st_c.output_bytes + 768u);
        EXPECT(verify_equal(z_p, z_out_nc, quiet.on_message));
    }

#ifndef _WIN32
    // Point 7: in-place hard link (nlink > 1) and read-only (0444) must be refused
    {
        const std::vector<uint8_t> filler = {0x0C, 0xFF, 0xFF, 0xFF, 0x80};
        const std::vector<uint8_t> idr = {0x65, 0x88, 0x84, 0x21};
        std::vector<uint8_t> s;
        append_vec(s, lp_nal(idr)); append_vec(s, lp_nal(filler));
        const auto mp4 = make_synthetic_mp4({s}, true, 64, 0, 0, 0, false, false);

        const fs::path hl1 = dir / "rev_hl1.mp4";
        const fs::path hl2 = dir / "rev_hl2.mp4";
        std::error_code ec;
        fs::remove(hl1, ec); fs::remove(hl2, ec);
        write_bytes(hl1, mp4);
        fs::create_hard_link(hl1, hl2, ec);
        EXPECT(!ec);
        EXPECT(!clean_file(hl1, hl1, quiet));
        EXPECT(read_bytes(hl1) == mp4);
        EXPECT(read_bytes(hl2) == mp4);

        const fs::path ro = dir / "rev_ro.mp4";
        write_bytes(ro, mp4);
        ::chmod(ro.c_str(), 0444);
        EXPECT(!clean_file(ro, ro, quiet));
        EXPECT(read_bytes(ro) == mp4);
        ::chmod(ro.c_str(), 0644);
    }
#endif

    // Point 8: C2PA manifest uuid box must be refused
    {
        const std::vector<uint8_t> idr = lp_nal({0x65, 0x88, 0x84, 0x21});
        auto mp4 = make_synthetic_mp4({idr}, true, 32, 0, 0, 0, false, false);
        const std::vector<uint8_t> c2pa_uuid = {
            0xD8, 0xFE, 0xC3, 0xD6, 0x1B, 0x0E, 0x48, 0x3C,
            0x92, 0x97, 0x58, 0x28, 0x87, 0x7E, 0xC4, 0x81,
            'c', '2', 'p', 'a'
        };
        const auto ubox = make_box("uuid", c2pa_uuid);
        const std::size_t ftyp_sz = make_ftyp().size();
        std::vector<uint8_t> c2pa_file;
        c2pa_file.insert(c2pa_file.end(), mp4.begin(), mp4.begin() + static_cast<std::ptrdiff_t>(ftyp_sz));
        append_vec(c2pa_file, ubox);
        std::vector<uint8_t> rest(mp4.begin() + static_cast<std::ptrdiff_t>(ftyp_sz), mp4.end());
        for (std::size_t i = 0; i + 16 <= rest.size(); ++i) {
            if (std::memcmp(rest.data() + i, "stco", 4) == 0) {
                write_be32(rest.data() + i + 12, read_be32(rest.data() + i + 12) + static_cast<uint32_t>(ubox.size()));
                break;
            }
        }
        append_vec(c2pa_file, rest);
        const fs::path in_p = dir / "rev_c2pa.mp4";
        write_bytes(in_p, c2pa_file);
        EXPECT(!clean_file(in_p, dir / "rev_c2pa_out.mp4", quiet));
    }

    // Point 9: --strip-annexb-aud promotes the following 3-byte start code to 4-byte (Annex B.1.2)
    {
        const std::vector<uint8_t> sc4 = {0, 0, 0, 1};
        const std::vector<uint8_t> sc3 = {0, 0, 1};
        std::vector<uint8_t> ab;
        append_vec(ab, sc4); append_vec(ab, {0x09, 0x10}); // AUD AU 0
        append_vec(ab, sc3); append_vec(ab, kH264Sps0);
        append_vec(ab, sc3); append_vec(ab, kH264Pps0);
        append_vec(ab, sc3); append_vec(ab, {0x65, 0x88, 0x84, 0x21});
        append_vec(ab, sc4); append_vec(ab, {0x09, 0x30}); // AUD AU 1
        append_vec(ab, sc3); append_vec(ab, {0x41, 0x9A, 0x22, 0x33});

        const fs::path in_p = dir / "rev_ab_aud.h264";
        const fs::path out_p = dir / "rev_ab_aud_out.h264";
        write_bytes(in_p, ab);
        Config acfg = quiet;
        acfg.strip_annexb_aud = true;
        EXPECT(clean_file(in_p, out_p, acfg));
        const auto out = read_bytes(out_p);
        // AU 0 (SPS) and AU 1 (slice 0x41) must both start with 4-byte 00 00 00 01!
        EXPECT(out.size() >= 5u && out[0] == 0 && out[1] == 0 && out[2] == 0 && out[3] == 1 && out[4] == 0x67);
        bool slice_has_sc4 = false;
        for (std::size_t i = 4; i < out.size(); ++i) {
            if (out[i] == 0x41u && out[i - 1] == 1 && out[i - 2] == 0 && out[i - 3] == 0 && out[i - 4] == 0) {
                slice_has_sc4 = true;
            }
        }
        EXPECT(slice_has_sc4);
        EXPECT(verify_equal(in_p, out_p, quiet.on_message));
    }

    // Point 10: distinct error messages for missing input, truncated MPEG-TS, and 192-byte M2TS + Stats::status
    {
        std::string last_msg;
        Config mcfg;
        mcfg.on_message = [&](MessageLevel, std::string_view sv) { last_msg = std::string(sv); };
        Stats st_miss;
        EXPECT(!clean_file(dir / "definitely_missing_file.mp4", dir / "x.mp4", mcfg, &st_miss));
        EXPECT(st_miss.status == Status::error);
        EXPECT(last_msg.find("cannot open") != std::string::npos);

        std::vector<uint8_t> cut_ts(188 * 4 + 17, 0xFF);
        for (int i = 0; i < 4; ++i) {
            cut_ts[static_cast<std::size_t>(i) * 188u] = 0x47u;
            cut_ts[static_cast<std::size_t>(i) * 188u + 3u] = 0x10u;
        }
        const fs::path cut_p = dir / "rev_cut.ts";
        write_bytes(cut_p, cut_ts);
        last_msg.clear();
        Stats st_cut;
        EXPECT(!clean_file(cut_p, dir / "rev_cut_out.ts", mcfg, &st_cut));
        EXPECT(st_cut.status == Status::skipped);
        EXPECT(last_msg.find("188") != std::string::npos);

        std::vector<uint8_t> m2ts(192 * 4, 0xFF);
        for (int i = 0; i < 4; ++i) {
            m2ts[static_cast<std::size_t>(i) * 192u + 4u] = 0x47u;
            m2ts[static_cast<std::size_t>(i) * 192u + 7u] = 0x10u;
        }
        const fs::path m2ts_p = dir / "rev_bdav.m2ts";
        write_bytes(m2ts_p, m2ts);
        last_msg.clear();
        Stats st_m2;
        EXPECT(!clean_file(m2ts_p, dir / "rev_bdav_out.m2ts", mcfg, &st_m2));
        EXPECT(st_m2.status == Status::skipped);
        EXPECT(last_msg.find("192") != std::string::npos);
    }

    // Point 11: Apple QuickTime .mov VisualSampleEntry ending with 4 zero bytes must still be cleaned
    {
        const std::vector<uint8_t> filler = {0x0C, 0xFF, 0xFF, 0xFF, 0xFF, 0x80};
        const std::vector<uint8_t> idr = {0x65, 0x88, 0x84, 0x21};
        std::vector<uint8_t> s;
        append_vec(s, lp_nal(idr)); append_vec(s, lp_nal(filler));

        // build VisualSampleEntry with trailing 4 zero bytes
        std::vector<uint8_t> entry_p(78, 0);
        entry_p[7] = 1;
        append_vec(entry_p, make_box("avcC", make_avcc_payload(kH264Sps0, kH264Pps0)));
        entry_p.insert(entry_p.end(), 4, 0u); // QuickTime 4-byte zero terminator!
        std::vector<uint8_t> stsd_p(8, 0);
        write_be32(stsd_p.data() + 4, 1u);
        append_vec(stsd_p, make_box("avc1", entry_p));

        std::vector<uint8_t> stts_p(16, 0);
        write_be32(stts_p.data() + 4, 1u); write_be32(stts_p.data() + 8, 1u); write_be32(stts_p.data() + 12, 1000u);
        std::vector<uint8_t> stsc_p(20, 0);
        write_be32(stsc_p.data() + 4, 1u); write_be32(stsc_p.data() + 8, 1u); write_be32(stsc_p.data() + 12, 1u); write_be32(stsc_p.data() + 16, 1u);
        std::vector<uint8_t> stsz_p(16, 0);
        write_be32(stsz_p.data() + 8, 1u); write_be32(stsz_p.data() + 12, static_cast<uint32_t>(s.size()));

        auto build_qt = [&](uint32_t off) {
            std::vector<uint8_t> stco_p(12, 0);
            write_be32(stco_p.data() + 4, 1u); write_be32(stco_p.data() + 8, off);
            std::vector<uint8_t> stbl_p;
            append_vec(stbl_p, make_box("stsd", stsd_p));
            append_vec(stbl_p, make_box("stts", stts_p));
            append_vec(stbl_p, make_box("stsc", stsc_p));
            append_vec(stbl_p, make_box("stsz", stsz_p));
            append_vec(stbl_p, make_box("stco", stco_p));
            std::vector<uint8_t> minf_p;
            append_vec(minf_p, make_box("vmhd", std::vector<uint8_t>(12, 0)));
            append_vec(minf_p, make_dinf(true));
            append_vec(minf_p, make_box("stbl", stbl_p));
            std::vector<uint8_t> mdia_p;
            append_vec(mdia_p, make_mdhd(30000u, 1000u));
            append_vec(mdia_p, make_hdlr("vide"));
            append_vec(mdia_p, make_box("minf", minf_p));
            std::vector<uint8_t> trak_p;
            append_vec(trak_p, make_tkhd(1u, 1000u));
            append_vec(trak_p, make_box("mdia", mdia_p));
            std::vector<uint8_t> moov_p;
            append_vec(moov_p, make_mvhd(30000u, 1000u));
            append_vec(moov_p, make_box("trak", trak_p));
            return make_box("moov", moov_p);
        };
        const auto ftyp = make_ftyp();
        const auto m0 = build_qt(0);
        std::vector<uint8_t> qt;
        append_vec(qt, ftyp);
        append_vec(qt, build_qt(static_cast<uint32_t>(ftyp.size() + m0.size() + 8u)));
        append_vec(qt, make_box("mdat", s));

        const fs::path in_p = dir / "rev_qt_stsd_zero.mov";
        const fs::path out_p = dir / "rev_qt_stsd_zero_out.mov";
        write_bytes(in_p, qt);
        Stats st;
        EXPECT(clean_file(in_p, out_p, quiet, &st));
        EXPECT(st.video_tracks == 1u);
        EXPECT(st.filler_saved_bytes == 4u + filler.size());
        EXPECT(verify_equal(in_p, out_p, quiet.on_message));
    }

    // Reading-only R1: fMP4 with emsg or uuid inside moof/traf must be refused rather than losing metadata
    {
        std::vector<uint8_t> stbl_p;
        append_vec(stbl_p, make_sound_stsd("mp4a"));
        append_vec(stbl_p, make_box("stts", std::vector<uint8_t>(8, 0)));
        append_vec(stbl_p, make_box("stsc", std::vector<uint8_t>(8, 0)));
        append_vec(stbl_p, make_box("stsz", std::vector<uint8_t>(12, 0)));
        append_vec(stbl_p, make_box("stco", std::vector<uint8_t>(8, 0)));
        std::vector<uint8_t> minf_p;
        append_vec(minf_p, make_box("smhd", std::vector<uint8_t>(8, 0)));
        append_vec(minf_p, make_dinf(true));
        append_vec(minf_p, make_box("stbl", stbl_p));
        std::vector<uint8_t> mdia_p;
        append_vec(mdia_p, make_mdhd(48000u, 0u));
        append_vec(mdia_p, make_hdlr("soun"));
        append_vec(mdia_p, make_box("minf", minf_p));
        std::vector<uint8_t> trak_p;
        append_vec(trak_p, make_tkhd(1u, 0u));
        append_vec(trak_p, make_box("mdia", mdia_p));
        std::vector<uint8_t> trex_p;
        append_be32(trex_p, 0u); append_be32(trex_p, 1u); append_be32(trex_p, 1u);
        append_be32(trex_p, 1024u); append_be32(trex_p, 4u); append_be32(trex_p, 0x02000000u);
        std::vector<uint8_t> moov_p;
        append_vec(moov_p, make_mvhd(48000u, 0u));
        append_vec(moov_p, make_box("trak", trak_p));
        append_vec(moov_p, make_box("mvex", make_box("trex", trex_p)));

        std::vector<uint8_t> mfhd_p; append_be32(mfhd_p, 0u); append_be32(mfhd_p, 1u);
        std::vector<uint8_t> tfhd_p; append_be32(tfhd_p, 0x020000u); append_be32(tfhd_p, 1u);
        std::vector<uint8_t> trun_p; append_be32(trun_p, 0x00000001u); append_be32(trun_p, 1u); append_be32(trun_p, 0u);
        std::vector<uint8_t> traf_p;
        append_vec(traf_p, make_box("tfhd", tfhd_p));
        append_vec(traf_p, make_box("trun", trun_p));
        append_vec(traf_p, make_box("uuid", std::vector<uint8_t>(20, 0x77))); // custom uuid inside traf!
        std::vector<uint8_t> mp;
        append_vec(mp, make_box("mfhd", mfhd_p));
        append_vec(mp, make_box("traf", traf_p));
        auto moof = make_box("moof", mp);
        // patch data_offset in trun
        for (std::size_t i = 0; i + 20 <= moof.size(); ++i) {
            if (std::memcmp(moof.data() + i, "trun", 4) == 0) {
                write_be32(moof.data() + i + 12, static_cast<uint32_t>(moof.size() + 8u));
                break;
            }
        }
        std::vector<uint8_t> fmp4_uuid;
        append_vec(fmp4_uuid, make_ftyp());
        append_vec(fmp4_uuid, make_box("moov", moov_p));
        append_vec(fmp4_uuid, make_box("emsg", std::vector<uint8_t>(24, 0x11)));
        append_vec(fmp4_uuid, moof);
        append_vec(fmp4_uuid, make_box("mdat", {1, 2, 3, 4}));
        const fs::path in_p = dir / "rev_fmp4_emsg.mp4";
        write_bytes(in_p, fmp4_uuid);
        Stats st_emsg;
        EXPECT(!clean_file(in_p, dir / "rev_fmp4_emsg_out.mp4", quiet, &st_emsg));
        EXPECT(st_emsg.status == Status::skipped);
    }

    // Reading-only R1b: fMP4 per-sample dependency flags preserved via sdtp on defragmentation
    {
        std::vector<uint8_t> stbl_p;
        append_vec(stbl_p, make_visual_stsd("avc1", "avcC", make_avcc_payload(kH264Sps0, kH264Pps0)));
        append_vec(stbl_p, make_box("stts", std::vector<uint8_t>(8, 0)));
        append_vec(stbl_p, make_box("stsc", std::vector<uint8_t>(8, 0)));
        append_vec(stbl_p, make_box("stsz", std::vector<uint8_t>(12, 0)));
        append_vec(stbl_p, make_box("stco", std::vector<uint8_t>(8, 0)));
        std::vector<uint8_t> minf_p;
        append_vec(minf_p, make_box("vmhd", std::vector<uint8_t>(12, 0)));
        append_vec(minf_p, make_dinf(true));
        append_vec(minf_p, make_box("stbl", stbl_p));
        std::vector<uint8_t> mdia_p;
        append_vec(mdia_p, make_mdhd(30000u, 0u));
        append_vec(mdia_p, make_hdlr("vide"));
        append_vec(mdia_p, make_box("minf", minf_p));
        std::vector<uint8_t> trak_p;
        append_vec(trak_p, make_tkhd(1u, 0u));
        append_vec(trak_p, make_box("mdia", mdia_p));
        std::vector<uint8_t> trex_p;
        append_be32(trex_p, 0u); append_be32(trex_p, 1u); append_be32(trex_p, 1u);
        append_be32(trex_p, 1000u); append_be32(trex_p, 0u); append_be32(trex_p, 0x01010000u);
        std::vector<uint8_t> moov_p;
        append_vec(moov_p, make_mvhd(30000u, 0u));
        append_vec(moov_p, make_box("trak", trak_p));
        append_vec(moov_p, make_box("mvex", make_box("trex", trex_p)));

        const auto idr = lp_nal({0x65, 0x88, 0x84, 0x21});
        const auto disp_b = lp_nal({0x01, 0x9E, 0x44, 0x55});
        std::vector<uint8_t> mdat_p;
        append_vec(mdat_p, idr); append_vec(mdat_p, disp_b);

        auto build_moof = [&](int32_t data_off) {
            std::vector<uint8_t> mfhd_p; append_be32(mfhd_p, 0u); append_be32(mfhd_p, 1u);
            std::vector<uint8_t> tfhd_p; append_be32(tfhd_p, 0x020000u); append_be32(tfhd_p, 1u);
            std::vector<uint8_t> trun_p;
            append_be32(trun_p, 0x00000601u); // data_offset + sample_size + sample_flags
            append_be32(trun_p, 2u);
            append_be32(trun_p, static_cast<uint32_t>(data_off));
            append_be32(trun_p, static_cast<uint32_t>(idr.size()));
            append_be32(trun_p, 0x02400000u); // depends_on=2, is_depended_on=1 (sync)
            append_be32(trun_p, static_cast<uint32_t>(disp_b.size()));
            append_be32(trun_p, 0x01810000u); // depends_on=1, is_depended_on=2 (disposable B, non-sync)
            std::vector<uint8_t> traf_p;
            append_vec(traf_p, make_box("tfhd", tfhd_p));
            append_vec(traf_p, make_box("trun", trun_p));
            std::vector<uint8_t> mp;
            append_vec(mp, make_box("mfhd", mfhd_p));
            append_vec(mp, make_box("traf", traf_p));
            return make_box("moof", mp);
        };
        const auto mf0 = build_moof(0);
        std::vector<uint8_t> fmp4_sdtp;
        append_vec(fmp4_sdtp, make_ftyp());
        append_vec(fmp4_sdtp, make_box("moov", moov_p));
        append_vec(fmp4_sdtp, make_box("sidx", std::vector<uint8_t>(64, 0)));
        append_vec(fmp4_sdtp, build_moof(static_cast<int32_t>(mf0.size() + 8u)));
        append_vec(fmp4_sdtp, make_box("mdat", mdat_p));

        const fs::path in_p = dir / "rev_fmp4_sdtp.mp4";
        const fs::path out_p = dir / "rev_fmp4_sdtp_out.mp4";
        write_bytes(in_p, fmp4_sdtp);
        Stats st_sd;
        EXPECT(clean_file(in_p, out_p, quiet, &st_sd));
        EXPECT(st_sd.status == Status::ok);
        EXPECT(verify_equal(in_p, out_p, quiet.on_message));
        const auto out_bytes = read_bytes(out_p);
        const std::string tag = "sdtp";
        const auto it = std::search(out_bytes.begin(), out_bytes.end(), tag.begin(), tag.end());
        EXPECT(it != out_bytes.end());
        if (it != out_bytes.end() && static_cast<std::size_t>(out_bytes.end() - it) >= 10u) {
            EXPECT(static_cast<uint8_t>(*(it + 8)) == 0x24u);
            EXPECT(static_cast<uint8_t>(*(it + 9)) == 0x18u);
        }
    }

    // Defect 1 (2026-12-24): stray stco outside stbl (damaged stbl size=8) alongside a valid track
    {
        const std::vector<uint8_t> idr = lp_nal({0x65, 0x88, 0x84, 0x21});
        const std::vector<uint8_t> aud_s = {0x21, 0x10, 0x05, 0x06};

        auto make_stts1 = []() {
            std::vector<uint8_t> p(16, 0);
            write_be32(p.data() + 4, 1u); write_be32(p.data() + 8, 1u); write_be32(p.data() + 12, 1000u);
            return make_box("stts", p);
        };
        auto make_stsc1 = []() {
            std::vector<uint8_t> p(20, 0);
            write_be32(p.data() + 4, 1u); write_be32(p.data() + 8, 1u);
            write_be32(p.data() + 12, 1u); write_be32(p.data() + 16, 1u);
            return make_box("stsc", p);
        };
        auto make_stsz1 = [](uint32_t sz) {
            std::vector<uint8_t> p(16, 0);
            write_be32(p.data() + 8, 1u); write_be32(p.data() + 12, sz);
            return make_box("stsz", p);
        };
        auto make_stco1 = [](uint32_t off) {
            std::vector<uint8_t> p(12, 0);
            write_be32(p.data() + 4, 1u); write_be32(p.data() + 8, off);
            return make_box("stco", p);
        };

        auto build_stray = [&](uint32_t off1, uint32_t off2, bool include_wide) {
            // track 1: damaged empty stbl (size=8) with stsd/stts/stsc/stsz/stco as direct children of minf
            std::vector<uint8_t> minf1_p;
            append_vec(minf1_p, make_box("vmhd", std::vector<uint8_t>(12, 0)));
            append_vec(minf1_p, make_dinf(true));
            append_vec(minf1_p, make_box("stbl", {})); // damaged size=8!
            append_vec(minf1_p, make_visual_stsd("avc1", "avcC", make_avcc_payload(kH264Sps0, kH264Pps0)));
            append_vec(minf1_p, make_stts1());
            append_vec(minf1_p, make_stsc1());
            append_vec(minf1_p, make_stsz1(static_cast<uint32_t>(idr.size())));
            append_vec(minf1_p, make_stco1(off1));
            std::vector<uint8_t> mdia1_p;
            append_vec(mdia1_p, make_mdhd(30000u, 1000u));
            append_vec(mdia1_p, make_hdlr("vide"));
            append_vec(mdia1_p, make_box("minf", minf1_p));
            std::vector<uint8_t> trak1_p;
            append_vec(trak1_p, make_tkhd(1u, 1000u));
            append_vec(trak1_p, make_box("mdia", mdia1_p));

            // track 2: normal valid audio track
            std::vector<uint8_t> stbl2_p;
            append_vec(stbl2_p, make_sound_stsd("mp4a"));
            append_vec(stbl2_p, make_stts1());
            append_vec(stbl2_p, make_stsc1());
            append_vec(stbl2_p, make_stsz1(static_cast<uint32_t>(aud_s.size())));
            append_vec(stbl2_p, make_stco1(off2));
            std::vector<uint8_t> minf2_p;
            append_vec(minf2_p, make_box("smhd", std::vector<uint8_t>(8, 0)));
            append_vec(minf2_p, make_dinf(true));
            append_vec(minf2_p, make_box("stbl", stbl2_p));
            std::vector<uint8_t> mdia2_p;
            append_vec(mdia2_p, make_mdhd(48000u, 1000u));
            append_vec(mdia2_p, make_hdlr("soun"));
            append_vec(mdia2_p, make_box("minf", minf2_p));
            std::vector<uint8_t> trak2_p;
            append_vec(trak2_p, make_tkhd(2u, 1000u));
            append_vec(trak2_p, make_box("mdia", mdia2_p));

            std::vector<uint8_t> moov_p;
            append_vec(moov_p, make_mvhd(30000u, 1000u));
            append_vec(moov_p, make_box("trak", trak1_p));
            append_vec(moov_p, make_box("trak", trak2_p));

            std::vector<uint8_t> mdat_p = idr;
            append_vec(mdat_p, aud_s);
            std::vector<uint8_t> out;
            append_vec(out, make_ftyp());
            if (include_wide) append_vec(out, make_box("wide", {}));
            append_vec(out, make_box("mdat", mdat_p));
            append_vec(out, make_box("moov", moov_p));
            return out;
        };
        const uint32_t base_off = static_cast<uint32_t>(make_ftyp().size() + 8u + 8u);
        const auto stray_in = build_stray(base_off, base_off + static_cast<uint32_t>(idr.size()), true);
        // simulate pre-fix bug: wide removed, track 2 stco shifted by -8, track 1 stray stco left stale
        const auto stray_bad = build_stray(base_off, base_off - 8u + static_cast<uint32_t>(idr.size()), false);

        const fs::path in_p = dir / "rev_stray_stco.mov";
        const fs::path out_p = dir / "rev_stray_stco_out.mov";
        const fs::path bad_p = dir / "rev_stray_stco_bad.mov";
        write_bytes(in_p, stray_in);
        write_bytes(bad_p, stray_bad);
        Stats st;
        EXPECT(!clean_file(in_p, out_p, quiet, &st));
        EXPECT(st.status == Status::skipped);
        EXPECT(!fs::exists(out_p));
        EXPECT(!verify_equal(in_p, bad_p, quiet.on_message));
    }

    // Defect 2 (2026-12-24): iloc hidden inside meco/meta (and inside unknown box) must be refused & rejected by --verify
    {
        const std::vector<uint8_t> idr = lp_nal({0x65, 0x88, 0x84, 0x21});
        auto mp4 = make_synthetic_mp4({idr}, true, 16, 0, 0, 0, false, false);
        std::vector<uint8_t> meta_p(4, 0);
        append_vec(meta_p, make_box("iloc", std::vector<uint8_t>(22, 0x01)));
        const auto meco = make_box("meco", make_box("meta", meta_p));

        std::vector<uint8_t> with_meco = mp4;
        append_vec(with_meco, meco);
        const fs::path in_p = dir / "rev_meco_iloc.mp4";
        const fs::path out_p = dir / "rev_meco_iloc_out.mp4";
        write_bytes(in_p, with_meco);
        Stats st;
        EXPECT(!clean_file(in_p, out_p, quiet, &st));
        EXPECT(st.status == Status::skipped);
        EXPECT(!fs::exists(out_p));

        // simulate pre-fix bug: top free removed and stco shifted, leaving meco/meta/iloc stale
        auto shrunk = make_synthetic_mp4({idr}, true, 0, 0, 0, 0, false, false);
        append_vec(shrunk, meco);
        const fs::path bad_p = dir / "rev_meco_iloc_bad.mp4";
        write_bytes(bad_p, shrunk);
        EXPECT(!verify_equal(in_p, bad_p, quiet.on_message));

        // also test unknown container inside moov holding saio
        const auto unk_saio = make_box("xxxx", make_box("saio", std::vector<uint8_t>(16, 0)));
        const auto moov_unk = make_synthetic_mp4({idr}, true, 16, 0, 0, 0, false, false, false, &unk_saio);
        const fs::path unk_p = dir / "rev_unk_saio.mp4";
        write_bytes(unk_p, moov_unk);
        Stats st_u;
        EXPECT(!clean_file(unk_p, dir / "rev_unk_saio_out.mp4", quiet, &st_u));
        EXPECT(st_u.status == Status::skipped);
    }

    // Defect 1 (2026-12-24 #2): H.264/HEVC filler NAL and AV1 OBU_PADDING with non-filler payload must be kept & verified
    {
        // H.264 length-prefixed sample (MP4)
        const std::vector<uint8_t> idr = {0x65, 0x88, 0x84, 0x21, 0xA0};
        const std::vector<uint8_t> text_filler = {0x0C, 0xFF, 0xFF, 'N', 'O', 'T', 'A', 0xFF, 0x80};
        const std::vector<uint8_t> bad_tail_filler = {0x0C, 0xFF, 0x80, 0x01};
        const std::vector<uint8_t> no_trail_filler = {0x0C, 0xFF, 0xFF};
        const std::vector<uint8_t> real_filler = {0x0C, 0xFF, 0xFF, 0x80, 0x00};

        std::vector<uint8_t> s_h264;
        append_vec(s_h264, lp_nal(idr));
        append_vec(s_h264, lp_nal(text_filler));
        append_vec(s_h264, lp_nal(bad_tail_filler));
        append_vec(s_h264, lp_nal(no_trail_filler));
        append_vec(s_h264, lp_nal(real_filler));
        const auto sr_h = clean_sample(s_h264.data(), s_h264.size(), VideoCodec::h264, 4, {}, false, quiet);
        EXPECT(sr_h.parsed && sr_h.shrunk);
        EXPECT(sr_h.filler_saved_bytes == 4u + real_filler.size());
        EXPECT(verify_sample_equal(s_h264.data(), s_h264.size(), sr_h.data.data(), sr_h.data.size(),
                                   VideoCodec::h264, 4, {}, false, true, true));
        // removing text_filler must fail verify_sample_equal
        const auto only_idr = lp_nal(idr);
        EXPECT(!verify_sample_equal(s_h264.data(), s_h264.size(), only_idr.data(), only_idr.size(),
                                    VideoCodec::h264, 4, {}, false, true, true));

        // H.264 Annex-B file with non-standard filler text
        const std::vector<uint8_t> sc4 = {0, 0, 0, 1};
        std::vector<uint8_t> ab_in, ab_stripped;
        append_vec(ab_in, sc4); append_vec(ab_in, kH264Sps0);
        append_vec(ab_in, sc4); append_vec(ab_in, kH264Pps0);
        append_vec(ab_in, sc4); append_vec(ab_in, idr);
        ab_stripped = ab_in;
        append_vec(ab_in, sc4); append_vec(ab_in, text_filler);
        const fs::path ab_in_p = dir / "rev_filler_text.264";
        const fs::path ab_out_p = dir / "rev_filler_text_out.264";
        const fs::path ab_bad_p = dir / "rev_filler_text_bad.264";
        write_bytes(ab_in_p, ab_in);
        write_bytes(ab_bad_p, ab_stripped);
        Stats st_ab;
        EXPECT(clean_file(ab_in_p, ab_out_p, quiet, &st_ab));
        EXPECT(st_ab.status == Status::unchanged);
        EXPECT(st_ab.filler_saved_bytes == 0u);
        EXPECT(read_bytes(ab_out_p) == ab_in);
        EXPECT(!verify_equal(ab_in_p, ab_bad_p, quiet.on_message));

        // HEVC FD_NUT (38) with non-0xFF payload
        const std::vector<uint8_t> hevc_idr = {0x26, 0x01, 0xAF, 0x08};
        const std::vector<uint8_t> hevc_text_fd = {0x4C, 0x01, 0xFF, 'N', 'O', 'T', 'A', 0x80};
        std::vector<uint8_t> s_hevc;
        append_vec(s_hevc, lp_nal(hevc_idr));
        append_vec(s_hevc, lp_nal(hevc_text_fd));
        const auto sr_he = clean_sample(s_hevc.data(), s_hevc.size(), VideoCodec::hevc, 4, {}, false, quiet);
        EXPECT(sr_he.parsed && !sr_he.shrunk && sr_he.data == s_hevc);
        const auto only_hevc_idr = lp_nal(hevc_idr);
        EXPECT(!verify_sample_equal(s_hevc.data(), s_hevc.size(), only_hevc_idr.data(), only_hevc_idr.size(),
                                    VideoCodec::hevc, 4, {}, false, true, true));

        // AV1 OBU_PADDING (15) with non-zero payload kept; trailing-bit 0x80 + zeros stripped
        const std::vector<uint8_t> av1_text_pad = {
            0x0A, 0x03, 1, 2, 3,
            0x7A, 0x04, 'N', 'O', 'T', 'A',
            0x7A, 0x04, 0x00, 0x00, 0x00, 0x80
        };
        const auto sr_av1 = clean_sample(av1_text_pad.data(), av1_text_pad.size(), VideoCodec::av1, 0, {}, false, quiet);
        EXPECT(sr_av1.parsed && sr_av1.shrunk);
        EXPECT(sr_av1.filler_saved_bytes == 6u);
        EXPECT(verify_sample_equal(av1_text_pad.data(), av1_text_pad.size(), sr_av1.data.data(), sr_av1.data.size(),
                                   VideoCodec::av1, 0, {}, false, false, true));
        const std::vector<uint8_t> av1_only_seq = {0x0A, 0x03, 1, 2, 3};
        EXPECT(!verify_sample_equal(av1_text_pad.data(), av1_text_pad.size(), av1_only_seq.data(), av1_only_seq.size(),
                                    VideoCodec::av1, 0, {}, false, false, true));
    }

    // Improvement 2 (2026-12-24 #2): fMP4 with initial moov samples + roll sgpd/sbgp defragments cleanly; non-roll sbgp refused
    {
        auto make_fmp4_with_sbgp = [&](const char (&gtype)[5]) {
            const std::vector<uint8_t> a_s = {0x21, 0x10, 0x05, 0x06};
            std::vector<uint8_t> stts_p(16, 0);
            write_be32(stts_p.data() + 4, 1u); write_be32(stts_p.data() + 8, 2u); write_be32(stts_p.data() + 12, 1024u);
            std::vector<uint8_t> stsc_p(20, 0);
            write_be32(stsc_p.data() + 4, 1u); write_be32(stsc_p.data() + 8, 1u); write_be32(stsc_p.data() + 12, 2u); write_be32(stsc_p.data() + 16, 1u);
            std::vector<uint8_t> stsz_p(20, 0);
            write_be32(stsz_p.data() + 8, 2u); write_be32(stsz_p.data() + 12, 4u); write_be32(stsz_p.data() + 16, 4u);

            std::vector<uint8_t> sgpd_p;
            append_be32(sgpd_p, 0x01000000u);
            sgpd_p.insert(sgpd_p.end(), gtype, gtype + 4);
            append_be32(sgpd_p, 2u);
            append_be32(sgpd_p, 1u);
            sgpd_p.push_back(0xFFu); sgpd_p.push_back(0xFFu);

            std::vector<uint8_t> sbgp_p;
            append_be32(sbgp_p, 0u);
            sbgp_p.insert(sbgp_p.end(), gtype, gtype + 4);
            append_be32(sbgp_p, 1u);
            append_be32(sbgp_p, 2u); // initial 2 moov samples
            append_be32(sbgp_p, 1u);

            auto build_moov = [&](uint32_t mdat1_off) {
                std::vector<uint8_t> stco_p(12, 0);
                write_be32(stco_p.data() + 4, 1u); write_be32(stco_p.data() + 8, mdat1_off);
                std::vector<uint8_t> stbl_p;
                append_vec(stbl_p, make_sound_stsd("mp4a"));
                append_vec(stbl_p, make_box("stts", stts_p));
                append_vec(stbl_p, make_box("stsc", stsc_p));
                append_vec(stbl_p, make_box("stsz", stsz_p));
                append_vec(stbl_p, make_box("stco", stco_p));
                append_vec(stbl_p, make_box("sgpd", sgpd_p));
                append_vec(stbl_p, make_box("sbgp", sbgp_p));
                std::vector<uint8_t> minf_p;
                append_vec(minf_p, make_box("smhd", std::vector<uint8_t>(8, 0)));
                append_vec(minf_p, make_dinf(true));
                append_vec(minf_p, make_box("stbl", stbl_p));
                std::vector<uint8_t> mdia_p;
                append_vec(mdia_p, make_mdhd(48000u, 2048u));
                append_vec(mdia_p, make_hdlr("soun"));
                append_vec(mdia_p, make_box("minf", minf_p));
                std::vector<uint8_t> trak_p;
                append_vec(trak_p, make_tkhd(1u, 2048u));
                append_vec(trak_p, make_box("mdia", mdia_p));
                std::vector<uint8_t> trex_p;
                append_be32(trex_p, 0u); append_be32(trex_p, 1u); append_be32(trex_p, 1u);
                append_be32(trex_p, 1024u); append_be32(trex_p, 4u); append_be32(trex_p, 0x02000000u);
                std::vector<uint8_t> moov_p;
                append_vec(moov_p, make_mvhd(48000u, 2048u));
                append_vec(moov_p, make_box("trak", trak_p));
                append_vec(moov_p, make_box("mvex", make_box("trex", trex_p)));
                return make_box("moov", moov_p);
            };
            const auto ftyp = make_ftyp();
            const auto m0 = build_moov(0);
            const uint32_t mdat1_off = static_cast<uint32_t>(ftyp.size() + m0.size() + 8u);
            std::vector<uint8_t> mdat1_p;
            append_vec(mdat1_p, a_s); append_vec(mdat1_p, a_s);

            auto build_moof = [&](uint32_t seq, uint64_t tfdt, int32_t data_off) {
                std::vector<uint8_t> mfhd_p; append_be32(mfhd_p, 0u); append_be32(mfhd_p, seq);
                std::vector<uint8_t> tfhd_p; append_be32(tfhd_p, 0x020000u); append_be32(tfhd_p, 1u);
                std::vector<uint8_t> tfdt_p; append_be32(tfdt_p, 0x01000000u); append_be64(tfdt_p, tfdt);
                std::vector<uint8_t> trun_p; append_be32(trun_p, 0x00000001u); append_be32(trun_p, 2u); append_be32(trun_p, static_cast<uint32_t>(data_off));
                std::vector<uint8_t> traf_p;
                append_vec(traf_p, make_box("tfhd", tfhd_p));
                append_vec(traf_p, make_box("tfdt", tfdt_p));
                append_vec(traf_p, make_box("trun", trun_p));
                std::vector<uint8_t> mp;
                append_vec(mp, make_box("mfhd", mfhd_p));
                append_vec(mp, make_box("traf", traf_p));
                return make_box("moof", mp);
            };
            const auto mf0 = build_moof(1, 2048, 0);
            std::vector<uint8_t> out;
            append_vec(out, ftyp);
            append_vec(out, build_moov(mdat1_off));
            append_vec(out, make_box("mdat", mdat1_p));
            for (uint32_t f = 0; f < 2u; ++f) {
                append_vec(out, build_moof(f + 1u, 2048u + static_cast<uint64_t>(f) * 2048u,
                                           static_cast<int32_t>(mf0.size() + 8u)));
                append_vec(out, make_box("mdat", mdat1_p));
            }
            return out;
        };

        // roll sgpd/sbgp -> defragments and extends sbgp sample_count from 2 to 6
        const fs::path roll_in = dir / "rev_fmp4_roll.mp4";
        const fs::path roll_out = dir / "rev_fmp4_roll_out.mp4";
        write_bytes(roll_in, make_fmp4_with_sbgp("roll"));
        Stats st_r;
        EXPECT(clean_file(roll_in, roll_out, quiet, &st_r));
        EXPECT(st_r.status == Status::ok);
        EXPECT(st_r.mp4_fragments_merged == 2u);
        EXPECT(verify_equal(roll_in, roll_out, quiet.on_message));
        const auto rb = read_bytes(roll_out);
        const std::string stag = "sbgp";
        const auto it = std::search(rb.begin(), rb.end(), stag.begin(), stag.end());
        EXPECT(it != rb.end());
        if (it != rb.end() && static_cast<std::size_t>(rb.end() - it) >= 24u) {
            const uint32_t new_cnt = read_be32(&(*(it + 16)));
            EXPECT(new_cnt == 6u);
        }

        // non-roll sbgp (rap ) must still be refused
        const fs::path rap_in = dir / "rev_fmp4_rap.mp4";
        write_bytes(rap_in, make_fmp4_with_sbgp("rap "));
        Stats st_rap;
        EXPECT(!clean_file(rap_in, dir / "rev_fmp4_rap_out.mp4", quiet, &st_rap));
        EXPECT(st_rap.status == Status::skipped);
    }
}

} // namespace

int main() {
    const fs::path dir = fs::temp_directory_path() / "vidclean_unit_tests";
    std::error_code ec;
    fs::remove_all(dir, ec);
    fs::create_directories(dir, ec);

    test_h264_framing();
    test_hevc_framing();
    test_av1_framing();
    test_isobmff_nonfrag(dir);
    test_fmp4_defrag(dir);
    test_isobmff_refusals(dir);
    test_annexb(dir);
    test_mpegts(dir);
    test_library_discipline(dir);
    test_scaling(dir);
    test_review_dataloss_regressions(dir);
    test_review_container_regressions(dir);

    fs::remove_all(dir, ec);

    if (g_failures != 0) {
        std::fprintf(stderr, "vidclean_tests: %d failure(s)\n", g_failures);
        return EXIT_FAILURE;
    }
    std::printf("vidclean_tests: all 12 suites passed\n");
    return EXIT_SUCCESS;
}
