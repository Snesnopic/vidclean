#ifndef VIDCLEAN_IO_UTIL_HPP
#define VIDCLEAN_IO_UTIL_HPP

#include <cstddef>
#include <cstdint>
#include <vector>

namespace vidclean::detail {

inline uint16_t read_be16(const uint8_t* p) {
    return static_cast<uint16_t>((static_cast<uint32_t>(p[0]) << 8u) |
                                 static_cast<uint32_t>(p[1]));
}

inline uint32_t read_be32(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24u) |
           (static_cast<uint32_t>(p[1]) << 16u) |
           (static_cast<uint32_t>(p[2]) << 8u) |
           static_cast<uint32_t>(p[3]);
}

inline uint64_t read_be64(const uint8_t* p) {
    return (static_cast<uint64_t>(read_be32(p)) << 32u) |
           static_cast<uint64_t>(read_be32(p + 4));
}

inline uint32_t read_be_n(const uint8_t* p, uint8_t width) {
    uint32_t v = 0;
    for (uint8_t i = 0; i < width; ++i) {
        v = (v << 8u) | static_cast<uint32_t>(p[i]);
    }
    return v;
}

inline void write_be16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>((static_cast<unsigned>(v) >> 8u) & 0xFFu);
    p[1] = static_cast<uint8_t>(static_cast<unsigned>(v) & 0xFFu);
}

inline void write_be32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>((v >> 24u) & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 16u) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 8u) & 0xFFu);
    p[3] = static_cast<uint8_t>(v & 0xFFu);
}

inline void write_be64(uint8_t* p, uint64_t v) {
    write_be32(p, static_cast<uint32_t>(v >> 32u));
    write_be32(p + 4, static_cast<uint32_t>(v & 0xFFFFFFFFu));
}

inline void append_be16(std::vector<uint8_t>& out, uint16_t v) {
    out.push_back(static_cast<uint8_t>((static_cast<unsigned>(v) >> 8u) & 0xFFu));
    out.push_back(static_cast<uint8_t>(static_cast<unsigned>(v) & 0xFFu));
}

inline void append_be32(std::vector<uint8_t>& out, uint32_t v) {
    out.push_back(static_cast<uint8_t>((v >> 24u) & 0xFFu));
    out.push_back(static_cast<uint8_t>((v >> 16u) & 0xFFu));
    out.push_back(static_cast<uint8_t>((v >> 8u) & 0xFFu));
    out.push_back(static_cast<uint8_t>(v & 0xFFu));
}

inline void append_be64(std::vector<uint8_t>& out, uint64_t v) {
    append_be32(out, static_cast<uint32_t>(v >> 32u));
    append_be32(out, static_cast<uint32_t>(v & 0xFFFFFFFFu));
}

inline void append_be_n(std::vector<uint8_t>& out, uint32_t v, uint8_t width) {
    for (int i = static_cast<int>(width) - 1; i >= 0; --i) {
        out.push_back(static_cast<uint8_t>((v >> (static_cast<unsigned>(i) * 8u)) & 0xFFu));
    }
}

// av1 spec section 4.10.5 unsigned leb128 (up to 8 bytes, value < 2^32)
inline bool read_leb128(const uint8_t* data, std::size_t end, std::size_t& pos,
                        uint64_t& val_out, std::size_t& bytes_read) {
    uint64_t v = 0;
    for (std::size_t i = 0; i < 8u; ++i) {
        if (pos + i >= end) return false;
        const uint8_t b = data[pos + i];
        v |= static_cast<uint64_t>(b & 0x7Fu) << (i * 7u);
        if ((b & 0x80u) == 0u) {
            if (v > 0xFFFFFFFFULL) return false;
            val_out = v;
            bytes_read = i + 1u;
            pos += bytes_read;
            return true;
        }
    }
    return false;
}

inline std::size_t minimal_leb128_size(uint64_t v) {
    std::size_t n = 1;
    while (v >= 0x80ULL) {
        v >>= 7u;
        ++n;
    }
    return n;
}

inline void append_minimal_leb128(std::vector<uint8_t>& out, uint64_t v) {
    do {
        uint8_t b = static_cast<uint8_t>(v & 0x7Fu);
        v >>= 7u;
        if (v != 0u) b |= 0x80u;
        out.push_back(b);
    } while (v != 0u);
}

} // namespace vidclean::detail

#endif // VIDCLEAN_IO_UTIL_HPP
