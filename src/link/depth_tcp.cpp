#include "link/depth_tcp.h"

#include <cstddef>
#include <limits>
#include <stdexcept>

#include "link/little_endian.h"

namespace dev_board::link {

namespace {

bool fits_u16(int value) { return value >= 0 && value <= std::numeric_limits<std::uint16_t>::max(); }

}  // namespace

DepthHeader read_depth_header(const std::uint8_t* bytes) {
    DepthHeader header{};
    header.payload_size = static_cast<std::uint32_t>(little_endian::get(bytes, 4));
    header.frame_id = static_cast<std::uint32_t>(little_endian::get(bytes + 4, 4));
    header.timestamp_ms = little_endian::get(bytes + 8, 8);
    header.width = static_cast<std::uint16_t>(little_endian::get(bytes + 16, 2));
    header.height = static_cast<std::uint16_t>(little_endian::get(bytes + 18, 2));
    return header;
}

std::vector<std::uint8_t> encode_depth_frame(const DepthFrame& frame) {
    if (!fits_u16(frame.width) || !fits_u16(frame.height)) {
        throw std::invalid_argument("encode_depth_frame: width or height does not fit uint16");
    }
    const std::size_t pixels = static_cast<std::size_t>(frame.width) * static_cast<std::size_t>(frame.height);
    if (frame.depth_mm.size() != pixels) {
        throw std::invalid_argument("encode_depth_frame: depth_mm is not width x height");
    }
    std::vector<std::uint8_t> bytes;
    const std::uint64_t payload_bytes = depth_payload_bytes(frame.width, frame.height);
    bytes.reserve(kDepthHeaderBytes + static_cast<std::size_t>(payload_bytes));
    little_endian::put(bytes, payload_bytes, 4);
    little_endian::put(bytes, frame.frame_id, 4);
    little_endian::put(bytes, frame.timestamp_ms, 8);
    little_endian::put(bytes, static_cast<std::uint64_t>(frame.width), 2);
    little_endian::put(bytes, static_cast<std::uint64_t>(frame.height), 2);
    for (const std::uint16_t depth : frame.depth_mm) {
        little_endian::put(bytes, depth, 2);
    }
    return bytes;
}

}  // namespace dev_board::link
