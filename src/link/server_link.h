#pragma once

#include <optional>

#include "link/messages.h"

namespace dev_board::link {

// server 端的通訊邏輯：假 server 用，在測試裡當開發板端 link 的對手（M2 spec「模組」）。
// 不開 socket、不讀時鐘
class ServerLink {
public:
    // 收到開發板送來的 datagram。解不出來（長度不對、不認得的訊息種類或代碼）回空的
    std::optional<BoardMessage> on_datagram(const Datagram& datagram);
};

}  // namespace dev_board::link
