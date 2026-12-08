#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "link/messages.h"

namespace dev_board::link {

// server 端的通訊邏輯：假 server 用，在測試裡當開發板端 link 的對手（M2 spec「模組」）。
// 事件進、要送給開發板的 datagram 出。不開 socket、不讀時鐘
class ServerLink {
public:
    // session_id 是 server 這次啟動隨機產生的（§9.1）
    explicit ServerLink(std::uint32_t session_id);

    struct Received {
        // 解不出來（長度不對、不認得的訊息種類或代碼）是空的
        std::optional<BoardMessage> message;
        // 要送給開發板的 datagram（收到結果時的 ack），依序送出
        std::vector<Datagram> to_board;
    };
    // 收到開發板送來的 datagram
    Received on_datagram(const Datagram& datagram);

    // 按鈕送出的請求
    struct Request {
        std::uint32_t request_id;
        Datagram datagram;  // 要送給開發板的
    };
    // 推薦、換一個（exclude_last，§8.8）、確認。request_id 在這個 session 內遞增（§9.1）
    Request suggest();
    Request suggest_another();
    Request check();

private:
    Request request(ServerMessage::Payload payload);
    // 加上外層欄位（seq 遞增）編成 datagram
    Datagram encode(ServerMessage::Payload payload);

    std::uint32_t session_id_;
    std::uint32_t seq_ = 0;         // 下一則訊息的 seq（§9.1 每個發送端各自遞增）
    std::uint32_t request_id_ = 0;  // 下一個請求的 request_id，推薦和確認共用（§9.1 同一個 session 內遞增）
};

}  // namespace dev_board::link
