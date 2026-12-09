#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string_view>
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

// §9.2 `ack` 的 ack_type：收到的是哪一種訊息
enum class AckType { suggest_request, check_request, drop_suggestion, drop_check };

// enum 轉成 spec 裡的字串（§9.2 的 type），例如 AckType::drop_check → "drop_check"。
// 對應只寫這一份（CODING_STANDARDS G-3）。回傳的字串是靜態的
std::string_view to_string(AckType type);

// §9.2 `ack` 的 payload，雙向都用
struct Ack {
    AckType ack_type;
    std::uint32_t request_id;
};

// §9.2 `drop_suggestion` 的 payload。核心的 dev_board::DropSuggestion 另外帶每個位置的判斷，送出時不帶
struct DropSuggestion {
    std::uint32_t request_id;
    std::uint32_t request_session_id;  // 請求的 session_id（§9.1）
    std::optional<std::uint64_t> frame_timestamp;  // 判斷所用那一幀；從沒收過深度幀是空的
    bool ok;
    std::optional<DropPoint> point;       // ok 時才有：位置欄位（§9.2）
    std::optional<SuggestReason> reason;  // ok 時是空的
    // ok 時是空的；找不到時固定列 too_high、invalid_depth、terrain、excluded（§9.2 counts 的慣例）
    std::map<SuggestReason, int> counts;
};

// §9.2 `drop_check` 的 payload。核心的 dev_board::DropCheck 另外帶每一幀的判斷，送出時不帶
struct DropCheck {
    std::uint32_t request_id;
    std::uint32_t request_session_id;  // 請求的 session_id（§9.1）
    std::optional<std::uint64_t> frame_timestamp;  // 最後一幀的 sim time；從沒收過深度幀是空的
    bool ok;
    std::optional<CheckReason> reason;  // ok 時是空的
    std::map<CheckReason, int> counts;  // 只列出現過的原因，可能是空的（§9.2 counts 的慣例）
};

// 開發板送給 server 的一則訊息
struct BoardMessage {
    Envelope envelope;
    using Payload = std::variant<Ack, Height, DropSuggestion, DropCheck, Heartbeat>;
    Payload payload;
};

// server 送給開發板的一則訊息。請求的 payload 跟核心的 SuggestRequest、CheckRequest 一樣（§9.2）
struct ServerMessage {
    Envelope envelope;
    using Payload = std::variant<SuggestRequest, CheckRequest, Ack>;
    Payload payload;
};

}  // namespace dev_board::link
