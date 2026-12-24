#ifndef VIDCLEAN_ISOBMFF_HPP
#define VIDCLEAN_ISOBMFF_HPP

#include "messages.hpp"
#include "vidclean.hpp"

#include <filesystem>

namespace vidclean::detail {

bool is_isobmff_file(const std::filesystem::path& path);

bool clean_isobmff_file(const std::filesystem::path& input,
                        const std::filesystem::path& output,
                        const Config& cfg,
                        Messages& msg,
                        Stats* out_stats);

bool verify_isobmff_equal(const std::filesystem::path& a,
                          const std::filesystem::path& b,
                          Messages& msg);

} // namespace vidclean::detail

#endif // VIDCLEAN_ISOBMFF_HPP
