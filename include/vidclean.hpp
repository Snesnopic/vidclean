#ifndef VIDCLEAN_HPP
#define VIDCLEAN_HPP

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <string>
#include <string_view>
#include <vector>

namespace vidclean {

enum class MessageLevel : uint8_t { info, warning, error };

using MessageSink = std::function<void(MessageLevel, std::string_view)>;
using ParallelFor = std::function<void(std::size_t, const std::function<void(std::size_t)>&)>;

enum class ContainerFormat : uint8_t {
    unknown,
    isobmff,
    annexb_h264,
    annexb_hevc,
    mpegts
};

enum class VideoCodec : uint8_t {
    unknown,
    h264,
    hevc,
    av1
};

enum class Status : uint8_t {
    ok,
    unchanged,
    skipped,
    error
};

struct Config {
    unsigned max_threads = 0;
    ParallelFor parallel_for;
    MessageSink on_message;

    bool strip_filler = true;
    bool strip_aud = true;
    bool strip_annexb_aud = false;
    bool strip_dup_param_sets = true;
    bool strip_av1_td = true;
    bool minimize_av1_leb128 = true;

    bool defragment_mp4 = true;
    bool strip_mp4_padding = true;
    bool compact_mdat_gaps = true;
    bool strip_ts_null_packets = true;

    bool verify = true;
    bool verbose = false;
};

struct Stats {
    Status status = Status::error;
    ContainerFormat format = ContainerFormat::unknown;
    uint64_t input_bytes = 0;
    uint64_t output_bytes = 0;
    uint64_t video_tracks = 0;
    uint64_t samples_total = 0;
    uint64_t samples_shrunk = 0;
    uint64_t samples_skipped = 0;
    uint64_t filler_saved_bytes = 0;
    uint64_t sei_filler_saved_bytes = 0;
    uint64_t aud_saved_bytes = 0;
    uint64_t dup_param_saved_bytes = 0;
    uint64_t av1_td_saved_bytes = 0;
    uint64_t av1_leb128_saved_bytes = 0;
    uint64_t mp4_padding_saved_bytes = 0;
    uint64_t mp4_mdat_gap_saved_bytes = 0;
    uint64_t mp4_fragments_merged = 0;
    uint64_t ts_packets_total = 0;
    uint64_t ts_null_packets_stripped = 0;
};

struct SampleResult {
    bool parsed = false;
    bool shrunk = false;
    bool param_set_modified = false;
    std::vector<uint8_t> data;
    uint64_t filler_saved_bytes = 0;
    uint64_t sei_filler_saved_bytes = 0;
    uint64_t aud_saved_bytes = 0;
    uint64_t dup_param_saved_bytes = 0;
    uint64_t av1_td_saved_bytes = 0;
    uint64_t av1_leb128_saved_bytes = 0;
};

ContainerFormat detect_format(const std::filesystem::path& path);

SampleResult clean_sample(const uint8_t* sample,
                          std::size_t size,
                          VideoCodec codec,
                          uint8_t nal_length_size,
                          const std::vector<std::vector<uint8_t>>& config_param_sets,
                          bool allow_dup_param_strip,
                          const Config& cfg);

bool verify_sample_equal(const uint8_t* a,
                         std::size_t a_size,
                         const uint8_t* b,
                         std::size_t b_size,
                         VideoCodec codec,
                         uint8_t nal_length_size,
                         const std::vector<std::vector<uint8_t>>& config_param_sets,
                         bool allow_dup_param_strip,
                         bool allow_aud_strip,
                         bool allow_td_strip);

bool clean_file(const std::filesystem::path& input,
                const std::filesystem::path& output,
                const Config& cfg = {},
                Stats* out_stats = nullptr);

bool verify_equal(const std::filesystem::path& a,
                  const std::filesystem::path& b,
                  MessageSink on_message = {});

} // namespace vidclean

#endif // VIDCLEAN_HPP
