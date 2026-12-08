#include "link/depth_reader.h"

#include <iterator>

#include "link/depth_tcp.h"
#include "link/little_endian.h"

namespace dev_board::link::depth {

namespace {

using Header = Reader::Header;

// 表頭一個欄位一個欄位讀（§4），不把位元組直接當成 struct
Header read_header(const std::uint8_t* bytes) {
    Header header{};
    header.payload_size = static_cast<std::uint32_t>(little_endian::get(bytes, 4));
    header.frame_id = static_cast<std::uint32_t>(little_endian::get(bytes + 4, 4));
    header.timestamp_ms = little_endian::get(bytes + 8, 8);
    header.width = static_cast<std::uint16_t>(little_endian::get(bytes + 16, 2));
    header.height = static_cast<std::uint16_t>(little_endian::get(bytes + 18, 2));
    return header;
}

DepthFrame read_frame(const std::uint8_t* bytes) {
    const Header header = read_header(bytes);
    DepthFrame frame{header.frame_id, header.timestamp_ms, header.width, header.height, {}};
    const std::size_t pixels = static_cast<std::size_t>(header.width) * header.height;
    frame.depth_mm.resize(pixels);
    const std::uint8_t* payload = bytes + kDepthHeaderBytes;
    for (std::size_t i = 0; i < pixels; ++i) {
        frame.depth_mm[i] = static_cast<std::uint16_t>(little_endian::get(payload + 2 * i, 2));
    }
    return frame;
}

}  // namespace

Reader::Reader(const Intrinsics& expected) : width_(expected.width), height_(expected.height) {}

Reader::Read Reader::feed(const std::uint8_t* data, std::size_t size) {
    Read read;
    buffer_.insert(buffer_.end(), data, data + size);
    std::size_t at = 0;  // 下一個表頭的開頭
    std::optional<std::size_t> newest;  // 最後一個切完的幀的開頭：只有它要轉成 DepthFrame
    while (buffer_.size() - at >= kDepthHeaderBytes) {
        const Header header = read_header(buffer_.data() + at);
        if (!expected(header)) {
            // 錯亂的表頭留在 buffer 開頭，之後每次都再判成錯亂：這條連線之後的位元組都不收，等 reset
            read.corrupt = true;
            break;
        }
        const std::size_t frame_bytes = kDepthHeaderBytes + header.payload_size;
        if (buffer_.size() - at < frame_bytes) {
            break;
        }
        newest = at;
        at += frame_bytes;
        ++read.frames;
    }
    if (newest) {
        read.newest = read_frame(buffer_.data() + *newest);
    }
    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(at));
    return read;
}

// §4：payload_size 跟 width × height × 2 對不上就是資料錯亂；尺寸跟設定檔不同也是（M2 03 的決定），
// 讀完表頭就判，不用先收一個可能很大的 payload
bool Reader::expected(const Header& header) const {
    const std::uint64_t pixels = static_cast<std::uint64_t>(header.width) * header.height;
    return header.width == width_ && header.height == height_ && header.payload_size == pixels * 2;
}

void Reader::reset() { buffer_.clear(); }

}  // namespace dev_board::link::depth
