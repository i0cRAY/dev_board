#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "core/decision_core.h"

// 深度幀的 TCP 格式（dev_board_spec.md §4）：每幀 = 20 bytes 表頭＋深度資料，little-endian
namespace dev_board::link {

// §4 表頭：payload_size u32、frame_id u32、timestamp u64、width u16、height u16
constexpr std::size_t kDepthHeaderBytes = 20;

// §4 的表頭，一個欄位一個欄位讀出來的值
struct DepthHeader {
    std::uint32_t payload_size;
    std::uint32_t frame_id;
    std::uint64_t timestamp_ms;
    std::uint16_t width;
    std::uint16_t height;
};

// 一幀包成 TCP 上的位元組：表頭一個欄位一個欄位寫（§4），後面接 depth_mm。回放程式和測試用。
// depth_mm 的長度不是 width × height、或寬高不在 0～65535 時丟 std::invalid_argument
std::vector<std::uint8_t> encode_depth_frame(const DepthFrame& frame);

}  // namespace dev_board::link
