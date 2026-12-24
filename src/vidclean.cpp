#include "vidclean.hpp"
#include "annexb.hpp"
#include "isobmff.hpp"
#include "messages.hpp"
#include "mpegts.hpp"

#include <fstream>
#include <string>
#include <system_error>

namespace vidclean {

ContainerFormat detect_format(const std::filesystem::path& path) {
    if (detail::is_isobmff_file(path)) return ContainerFormat::isobmff;
    if (detail::is_mpegts_file(path)) return ContainerFormat::mpegts;
    const ContainerFormat ab = detail::detect_annexb_format(path);
    if (ab != ContainerFormat::unknown) return ab;
    return ContainerFormat::unknown;
}

bool clean_file(const std::filesystem::path& input,
                const std::filesystem::path& output,
                const Config& cfg,
                Stats* out_stats) {
    if (out_stats) *out_stats = Stats{};
    detail::Messages msg(cfg.on_message, cfg.verbose);

    std::error_code st_ec;
    const auto fstatus = std::filesystem::status(input, st_ec);
    if (st_ec || !std::filesystem::exists(fstatus)) {
        msg.report(MessageLevel::error, "cannot open " + input.u8string());
        msg.flush();
        return false;
    }
    if (std::filesystem::is_directory(fstatus)) {
        msg.report(MessageLevel::error, "cannot open directory: " + input.u8string());
        msg.flush();
        return false;
    }
    {
        std::ifstream probe(input, std::ios::binary);
        if (!probe) {
            msg.report(MessageLevel::error, "cannot open " + input.u8string());
            msg.flush();
            return false;
        }
    }

    std::string target_err;
    if (!detail::check_replace_target_safe(output, target_err)) {
        msg.report(MessageLevel::warning, target_err + ": " + output.u8string());
        if (out_stats) out_stats->status = Status::skipped;
        msg.flush();
        return false;
    }

    const ContainerFormat fmt = detect_format(input);
    bool ok = false;
    if (fmt == ContainerFormat::isobmff) {
        ok = detail::clean_isobmff_file(input, output, cfg, msg, out_stats);
    } else if (fmt == ContainerFormat::annexb_h264) {
        ok = detail::clean_annexb_file(input, output, false, cfg, msg, out_stats);
    } else if (fmt == ContainerFormat::annexb_hevc) {
        ok = detail::clean_annexb_file(input, output, true, cfg, msg, out_stats);
    } else if (fmt == ContainerFormat::mpegts) {
        ok = detail::clean_mpegts_file(input, output, cfg, msg, out_stats);
    } else {
        std::error_code sz_ec;
        const uint64_t fsz = std::filesystem::file_size(input, sz_ec);
        if (!sz_ec && fsz == 0u) {
            msg.report(MessageLevel::warning, "empty file: " + input.u8string());
        } else {
            const auto ts_probe = detail::probe_unsupported_mpegts(input);
            if (ts_probe == detail::MpegTsProbe::m2ts_192) {
                msg.report(MessageLevel::warning,
                           "unsupported 192-byte M2TS (BDAV) transport stream: " + input.u8string());
            } else if (ts_probe == detail::MpegTsProbe::truncated_188) {
                msg.report(MessageLevel::warning,
                           "truncated MPEG-TS stream (size is not a multiple of 188 bytes): " + input.u8string());
            } else {
                msg.report(MessageLevel::warning, "unrecognized video/container format: " + input.u8string());
            }
        }
        if (out_stats) out_stats->status = Status::skipped;
        ok = false;
    }
    msg.flush();
    return ok;
}

bool verify_equal(const std::filesystem::path& a,
                  const std::filesystem::path& b,
                  MessageSink on_message) {
    detail::Messages msg(std::move(on_message), false);
    const ContainerFormat fa = detect_format(a);
    const ContainerFormat fb = detect_format(b);
    bool ok = false;
    if (fa != fb || fa == ContainerFormat::unknown) {
        ok = false;
    } else if (fa == ContainerFormat::isobmff) {
        ok = detail::verify_isobmff_equal(a, b, msg);
    } else if (fa == ContainerFormat::annexb_h264) {
        ok = detail::verify_annexb_equal(a, b, false, msg);
    } else if (fa == ContainerFormat::annexb_hevc) {
        ok = detail::verify_annexb_equal(a, b, true, msg);
    } else if (fa == ContainerFormat::mpegts) {
        ok = detail::verify_mpegts_equal(a, b, msg);
    }
    msg.flush();
    return ok;
}

} // namespace vidclean
