#ifndef VIDCLEAN_MPEGTS_HPP
#define VIDCLEAN_MPEGTS_HPP

#include "messages.hpp"
#include "vidclean.hpp"

#include <filesystem>

namespace vidclean::detail {

enum class MpegTsProbe : uint8_t {
    none,
    truncated_188,
    m2ts_192
};

bool is_mpegts_file(const std::filesystem::path& path);
MpegTsProbe probe_unsupported_mpegts(const std::filesystem::path& path);

bool clean_mpegts_file(const std::filesystem::path& input,
                       const std::filesystem::path& output,
                       const Config& cfg,
                       Messages& msg,
                       Stats* out_stats);

bool verify_mpegts_equal(const std::filesystem::path& a,
                         const std::filesystem::path& b,
                         Messages& msg);

} // namespace vidclean::detail

#endif // VIDCLEAN_MPEGTS_HPP
