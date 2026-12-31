#include "vidclean.hpp"

#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <string>
#include <vector>

#ifndef VIDCLEAN_VERSION
#define VIDCLEAN_VERSION "1.0.0"
#endif

namespace {

void print_help() {
    std::fprintf(stderr,
        "Usage: vidclean [options] <input> [output]\n"
        "       vidclean --verify <file_a> <file_b>\n\n"
        "Losslessly cleans video framing and container overhead in ISOBMFF (.mp4/.mov/.m4v),\n"
        "Annex-B (.h264/.h265), and MPEG-TS (.ts) without decoding or re-encoding.\n"
        "If [output] is omitted, cleans <input> atomically in place.\n\n"
        "Options:\n"
        "  -t, --threads <N>          worker threads (0 = auto)\n"
        "  -v, --verbose              print per-tactic byte savings\n"
        "      --no-strip-filler      keep filler NALs, SEI filler_payload, and AV1 padding\n"
        "                             (recommended if strict HRD cbr_flag conformance is required)\n"
        "      --no-strip-aud         keep AUD NALs in ISOBMFF video samples\n"
        "      --strip-annexb-aud     also strip AUD NALs in raw Annex-B streams\n"
        "      --no-strip-dup-params  keep redundant in-band SPS/PPS/VPS in avc1/hvc1\n"
        "      --no-strip-av1-td      keep OBU_TEMPORAL_DELIMITER in ISOBMFF av01\n"
        "      --no-minimize-leb128   keep non-minimal AV1 obu_size LEB128 fields\n"
        "      --no-defragment        leave fragmented MP4 (moof) untouched\n"
        "      --no-strip-mp4-padding keep free/skip/wide boxes in MP4/MOV\n"
        "      --no-compact-mdat      keep unreferenced orphan byte gaps in mdat\n"
        "      --no-strip-ts-null     keep PID 0x1FFF null packets in MPEG-TS\n"
        "      --no-verify            skip built-in lossless verification\n"
        "      --verify <A> <B>       check lossless equivalence of two files\n"
        "  -h, --help                 show this help and exit\n"
        "      --version              print version and exit\n");
}

bool to_ascii_flag(const std::filesystem::path& p, std::string& out) {
#ifdef _WIN32
    const std::wstring& w = p.native();
    out.clear();
    out.reserve(w.size());
    for (wchar_t ch : w) {
        if (static_cast<unsigned int>(ch) > 0x7Fu) return false;
        out.push_back(static_cast<char>(ch));
    }
    return true;
#else
    out = p.native();
    return true;
#endif
}

const char* format_name(vidclean::ContainerFormat fmt) {
    switch (fmt) {
        case vidclean::ContainerFormat::isobmff: return "ISOBMFF";
        case vidclean::ContainerFormat::annexb_h264: return "ANNEXB-H264";
        case vidclean::ContainerFormat::annexb_hevc: return "ANNEXB-HEVC";
        case vidclean::ContainerFormat::mpegts: return "MPEG-TS";
        default: return "UNKNOWN";
    }
}

int run_cli(const std::vector<std::filesystem::path>& args) {
    if (args.empty()) {
        print_help();
        return EXIT_SUCCESS;
    }
    vidclean::Config cfg;
    bool verify_mode = false;
    std::vector<std::filesystem::path> pos;

    for (std::size_t i = 0; i < args.size(); ++i) {
        std::string arg;
        const bool ascii = to_ascii_flag(args[i], arg);
        if (ascii && (arg == "-h" || arg == "--help")) {
            print_help();
            return EXIT_SUCCESS;
        }
        if (ascii && arg == "--version") {
            std::printf("vidclean %s\n", VIDCLEAN_VERSION);
            return EXIT_SUCCESS;
        }
        if (ascii && (arg == "-v" || arg == "--verbose")) {
            cfg.verbose = true;
        } else if (ascii && arg == "--no-strip-filler") {
            cfg.strip_filler = false;
        } else if (ascii && arg == "--no-strip-aud") {
            cfg.strip_aud = false;
        } else if (ascii && arg == "--strip-annexb-aud") {
            cfg.strip_annexb_aud = true;
        } else if (ascii && arg == "--no-strip-dup-params") {
            cfg.strip_dup_param_sets = false;
        } else if (ascii && arg == "--no-strip-av1-td") {
            cfg.strip_av1_td = false;
        } else if (ascii && arg == "--no-minimize-leb128") {
            cfg.minimize_av1_leb128 = false;
        } else if (ascii && arg == "--no-defragment") {
            cfg.defragment_mp4 = false;
        } else if (ascii && arg == "--no-strip-mp4-padding") {
            cfg.strip_mp4_padding = false;
        } else if (ascii && arg == "--no-compact-mdat") {
            cfg.compact_mdat_gaps = false;
        } else if (ascii && arg == "--no-strip-ts-null") {
            cfg.strip_ts_null_packets = false;
        } else if (ascii && arg == "--no-verify") {
            cfg.verify = false;
        } else if (ascii && arg == "--verify") {
            verify_mode = true;
        } else if (ascii && (arg == "-t" || arg == "--threads")) {
            if (i + 1u >= args.size()) {
                std::fprintf(stderr, "Error: %s requires an argument\n", arg.c_str());
                return EXIT_FAILURE;
            }
            std::string val_str;
            if (!to_ascii_flag(args[++i], val_str)) {
                std::fprintf(stderr, "Error: invalid thread count\n");
                return EXIT_FAILURE;
            }
            char* end = nullptr;
            const long v = std::strtol(val_str.c_str(), &end, 10);
            if (!end || *end != '\0' || v < 0 || v > 1024) {
                std::fprintf(stderr, "Error: invalid thread count\n");
                return EXIT_FAILURE;
            }
            cfg.max_threads = static_cast<unsigned>(v);
        } else if (ascii && !arg.empty() && arg[0] == '-') {
            std::fprintf(stderr, "Error: unknown option '%s'\n", arg.c_str());
            return EXIT_FAILURE;
        } else {
            pos.push_back(args[i]);
        }
    }

    if (verify_mode) {
        if (pos.size() != 2u) {
            std::fprintf(stderr, "Error: --verify requires two file paths\n");
            return EXIT_FAILURE;
        }
        const bool ok = vidclean::verify_equal(pos[0], pos[1]);
        if (cfg.verbose) std::printf("%s\n", ok ? "OK" : "MISMATCH");
        return ok ? EXIT_SUCCESS : EXIT_FAILURE;
    }

    if (pos.empty() || pos.size() > 2u) {
        print_help();
        return EXIT_FAILURE;
    }

    const std::filesystem::path& input = pos[0];
    const std::filesystem::path& output = (pos.size() == 2u) ? pos[1] : input;

    vidclean::Stats st;
    if (!vidclean::clean_file(input, output, cfg, &st)) {
        return EXIT_FAILURE;
    }

    if (cfg.verbose) {
        const double pct = st.input_bytes
            ? 100.0 * static_cast<double>(st.input_bytes - st.output_bytes) / static_cast<double>(st.input_bytes)
            : 0.0;
        const std::string fname = input.filename().u8string();
        std::printf("%s [%s]: %llu -> %llu bytes (-%.2f%%)\n",
                    fname.c_str(),
                    format_name(st.format),
                    static_cast<unsigned long long>(st.input_bytes),
                    static_cast<unsigned long long>(st.output_bytes),
                    pct);
        if (st.format == vidclean::ContainerFormat::mpegts) {
            std::printf("  TS pkts=%llu null_stripped=%llu (%lluB)\n",
                        static_cast<unsigned long long>(st.ts_packets_total),
                        static_cast<unsigned long long>(st.ts_null_packets_stripped),
                        static_cast<unsigned long long>(st.ts_null_packets_stripped * 188ULL));
        } else {
            std::printf("  samples=%llu shrunk=%llu filler=%lluB sei_fill=%lluB aud=%lluB dup_ps=%lluB "
                        "av1_td=%lluB leb128=%lluB mp4_pad=%lluB mdat_gap=%lluB frags=%llu\n",
                        static_cast<unsigned long long>(st.samples_total),
                        static_cast<unsigned long long>(st.samples_shrunk),
                        static_cast<unsigned long long>(st.filler_saved_bytes),
                        static_cast<unsigned long long>(st.sei_filler_saved_bytes),
                        static_cast<unsigned long long>(st.aud_saved_bytes),
                        static_cast<unsigned long long>(st.dup_param_saved_bytes),
                        static_cast<unsigned long long>(st.av1_td_saved_bytes),
                        static_cast<unsigned long long>(st.av1_leb128_saved_bytes),
                        static_cast<unsigned long long>(st.mp4_padding_saved_bytes),
                        static_cast<unsigned long long>(st.mp4_mdat_gap_saved_bytes),
                        static_cast<unsigned long long>(st.mp4_fragments_merged));
        }
    }
    return EXIT_SUCCESS;
}

} // namespace

#ifdef _WIN32
int wmain(int argc, wchar_t** argv) {
    try {
        std::vector<std::filesystem::path> args;
        args.reserve(argc > 1 ? static_cast<std::size_t>(argc - 1) : 0u);
        for (int i = 1; i < argc; ++i) args.emplace_back(argv[i]);
        return run_cli(args);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "Error: %s\n", e.what());
        return EXIT_FAILURE;
    } catch (...) {
        std::fprintf(stderr, "Error: unknown exception\n");
        return EXIT_FAILURE;
    }
}
#else
int main(int argc, char** argv) {
    try {
        std::vector<std::filesystem::path> args;
        args.reserve(argc > 1 ? static_cast<std::size_t>(argc - 1) : 0u);
        for (int i = 1; i < argc; ++i) args.emplace_back(argv[i]);
        return run_cli(args);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "Error: %s\n", e.what());
        return EXIT_FAILURE;
    } catch (...) {
        std::fprintf(stderr, "Error: unknown exception\n");
        return EXIT_FAILURE;
    }
}
#endif
