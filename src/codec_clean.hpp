#ifndef VIDCLEAN_CODEC_CLEAN_HPP
#define VIDCLEAN_CODEC_CLEAN_HPP

#include "vidclean.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace vidclean::detail {

struct CodecConfigInfo {
    VideoCodec codec = VideoCodec::unknown;
    uint8_t nal_length_size = 0;
    bool allow_dup_param_strip = false;
    std::vector<std::vector<uint8_t>> param_sets;
};

bool parse_avcc(const uint8_t* data, std::size_t len, bool is_avc1_like, CodecConfigInfo& out);
bool parse_hvcc(const uint8_t* data, std::size_t len, bool is_hvc1_like, CodecConfigInfo& out);
bool parse_av1c(const uint8_t* data, std::size_t len, CodecConfigInfo& out);

// returns true if sei nal was valid and filler messages were stripped (empty out => drop whole nal)
bool clean_sei_nal(const uint8_t* nal, std::size_t len, bool is_hevc,
                   std::vector<uint8_t>& out_nal, bool& out_dropped_all);

// compares two sei nals ignoring filler_payload (payloadType == 3)
bool verify_sei_nals_equal(const uint8_t* a, std::size_t a_len,
                           const uint8_t* b, std::size_t b_len,
                           bool is_hevc);

// returns true if sei nal consists solely of valid filler_payload (payloadType == 3) messages
bool is_pure_filler_sei_nal(const uint8_t* nal, std::size_t len, bool is_hevc);

// returns true if nal is a valid H.264 (12) or HEVC (38) filler_data unit (0xFF* 0x80 0x00*)
bool is_valid_filler_nal(const uint8_t* nal, std::size_t len, bool is_hevc);

bool is_valid_h264_sps_header(const uint8_t* nal, std::size_t len);
bool is_valid_hevc_nal_header(const uint8_t* nal, std::size_t len);

bool sample_has_non_config_param_set(const uint8_t* sample, std::size_t size,
                                     VideoCodec codec, uint8_t nal_length_size,
                                     const std::vector<std::vector<uint8_t>>& config_param_sets);

} // namespace vidclean::detail

#endif // VIDCLEAN_CODEC_CLEAN_HPP
