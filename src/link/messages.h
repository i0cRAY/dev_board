#pragma once

#include <cstdint>
#include <optional>
#include <variant>
#include <vector>

#include "core/decision_core.h"

// 開發板和 server 之間的訊息（dev_board_spec.md §9），欄位的意思照 §9.1、§9.2。
// 線上的位元組排列只在 wire.cpp（M2 spec「暫定編碼」）
namespace dev_board::link {

// 一個 UDP datagram 的內容，放一則訊息（§9.1）
using Datagram = std::vector<std::uint8_t>;

// §9.1 的共同外層欄位（`type` 由 payload 的型別決定）
struct Envelope {
    std::uint32_t session_id;  // 發送端每次啟動時隨機產生
    std::uint32_t seq;         // 每個發送端各自遞增
    std::optional<std::uint64_t> timestamp_ms;  // 最後已知的 sim time；從沒收過是空的
};

// §9.2 `height` 的 payload。核心的 dev_board::Height 另外帶資料狀態，送出時不帶
struct Height {
    std::optional<double> agl;  // 公尺；量不到或資料不能用時是空的
};

// §9.2 `heartbeat` 的 payload
struct Heartbeat {
    DataState state;
    std::uint16_t fps;  // 最近 1 秒收到的深度幀數
};

// 開發板送給 server 的一則訊息
struct BoardMessage {
    Envelope envelope;
    using Payload = std::variant<Height, Heartbeat>;
    Payload payload;
};

}  // namespace dev_board::link
