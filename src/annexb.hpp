#ifndef VIDCLEAN_ANNEXB_HPP
#define VIDCLEAN_ANNEXB_HPP

#include "messages.hpp"
#include "vidclean.hpp"

#include <filesystem>

namespace vidclean::detail {

ContainerFormat detect_annexb_format(const std::filesystem::path& path);

bool clean_annexb_file(const std::filesystem::path& input,
                       const std::filesystem::path& output,
                       bool is_hevc,
                       const Config& cfg,
                       Messages& msg,
                       Stats* out_stats);

bool verify_annexb_equal(const std::filesystem::path& a,
                         const std::filesystem::path& b,
                         bool is_hevc,
                         Messages& msg);

} // namespace vidclean::detail

#endif // VIDCLEAN_ANNEXB_HPP
