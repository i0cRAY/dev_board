#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "core/decision_core.h"
#include "link/messages.h"

namespace dev_board::link {

// server 端的通訊邏輯：假 server 用，在測試裡當開發板端 link 的對手（M2 spec「模組」）。
// 事件進、要送給開發板的 datagram 出。不開 socket、不讀時鐘：「現在」由呼叫端帶進來（CODING_STANDARDS A-1、A-2）。
// server 重啟就是建一個新的 ServerLink（新的 session_id，seq 和 request_id 從頭開始，§9.1）
class ServerLink {
public:
    // session_id 是 server 這次啟動隨機產生的（§9.1）
    explicit ServerLink(std::uint32_t session_id);

    struct Received {
        // 解不出來（長度不對、不認得的訊息種類或代碼）是空的
        std::optional<BoardMessage> message;
        // false：依 §9.1 丟掉的（height、heartbeat 的 seq 比上一則舊；結果不是正在等的、或 request_session_id 不是
        // 這個 server 的），解得出來，可以印出來，但不算收到。解不出來時沒有意義
        bool accepted = true;
        // 要送給開發板的 datagram（收到結果時的 ack），依序送出
        std::vector<Datagram> to_board;
    };
    // 收到開發板送來的 datagram。結果不管收不收都回 ack（§9.1）；請求的 ack 用來停止重送
    Received on_datagram(const Datagram& datagram, Now now);
    // 按鈕送出的請求，或重送的請求
    struct Request {
        std::uint32_t request_id;
        Datagram datagram;  // 要送給開發板的
        ServerMessage::Payload payload;  // datagram 裡的內容，呼叫端印出來看用
    };
    // 時間前進：要重送的請求（300 ms 沒收到 ack、ack 後 2.5 秒沒結果再問一次），依序送出。
    // 呼叫端常常呼叫（假 server 每 50 ms），now 不能比上一次小
    std::vector<Request> on_tick(Now now);

    // 推薦、換一個（exclude_last，§8.8）、確認。request_id 在這個 session 內遞增（§9.1）。
    // 新的請求取代同一類（推薦、確認各一類）正在等的舊的：舊的不再重送，它的結果也不收（§9.1）
    Request suggest(Now now);
    Request suggest_another(Now now);
    Request check(Now now);

private:
    // 一類指令（推薦或確認）正在等結果的那一個請求
    struct Awaited {
        std::uint32_t request_id;
        ServerMessage::Payload request;
        Now sent_at;                // 最近一次送出（含重送）的時間
        int resends = 0;            // 沒收到 ack 重送過幾次
        std::optional<Now> acked_at;  // 開發板回 ack 的時間；還沒收到是空的
        bool asked_again = false;   // 等結果逾時，已經再問過一次
    };

    Request request(ServerMessage::Payload payload, std::optional<Awaited>& awaited, Now now);
    // 一類指令要重送的：沒 ack 的請求、等結果逾時再問一次的，接在 to_board 後面
    void resend(std::optional<Awaited>& awaited, Now now, std::vector<Request>& to_board);
    void resend_unacked(Awaited& awaited, Now now, std::vector<Request>& to_board);
    void ask_again(Awaited& awaited, Now now, std::vector<Request>& to_board);
    // 收到開發板的 ack（請求的）：停止重送，開始算等結果的時間
    void on_board_ack(const Ack& ack, Now now);
    // 收到的結果是不是正在等的：是就不再等，回傳 true
    bool take_result(std::optional<Awaited>& awaited, std::uint32_t request_id, std::uint32_t request_session_id);
    // 加上外層欄位（seq 遞增）編成 datagram
    Datagram encode(ServerMessage::Payload payload);

    std::uint32_t session_id_;
    std::uint32_t seq_ = 0;         // 下一則訊息的 seq（§9.1 每個發送端各自遞增）
    std::uint32_t request_id_ = 0;  // 下一個請求的 request_id，推薦和確認共用（§9.1 同一個 session 內遞增）
    std::optional<Awaited> suggest_;  // 正在等結果的推薦（換一個也算）
    std::optional<Awaited> check_;    // 正在等結果的確認
    // §9.1 height、heartbeat 的 seq 去舊：開發板（這個 session_id）各自最近一則的 seq
    std::optional<std::uint32_t> board_session_;
    std::optional<std::uint32_t> last_height_seq_;
    std::optional<std::uint32_t> last_heartbeat_seq_;
};

}  // namespace dev_board::link
