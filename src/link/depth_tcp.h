#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "core/decision_core.h"

// 深度幀的 TCP 格式（dev_board_spec.md §4）：每幀 = 20 bytes 表頭＋深度資料，little-endian
namespace dev_board::link {

// §4 表頭：payload_size u32、frame_id u32、timestamp u64、width u16、height u16
constexpr std::size_t kDepthHeaderBytes = 20;

// §4：深度資料是 width × height 個 uint16（毫米），表頭的 payload_size 應該等於這個長度
constexpr std::uint64_t depth_payload_bytes(std::uint64_t width, std::uint64_t height) { return width * height * 2; }

// §4 的表頭，一個欄位一個欄位讀出來的值
struct DepthHeader {
    std::uint32_t payload_size;
    std::uint32_t frame_id;
    std::uint64_t timestamp_ms;
    std::uint16_t width;
    std::uint16_t height;
};

// 從 bytes 開頭讀一個表頭，一個欄位一個欄位讀（§4）。呼叫端確定 bytes 至少有 kDepthHeaderBytes 個。
// 接收端（link 的 depth::Reader）和回放程式切幀都用這一份
DepthHeader read_depth_header(const std::uint8_t* bytes);

// 一幀包成 TCP 上的位元組：表頭一個欄位一個欄位寫（§4），後面接 depth_mm。回放程式和測試用。
// depth_mm 的長度不是 width × height、或寬高不在 0～65535 時丟 std::invalid_argument
std::vector<std::uint8_t> encode_depth_frame(const DepthFrame& frame);

}  // namespace dev_board::link
