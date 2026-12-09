#pragma once

#include <optional>

#include "link/messages.h"

// link 內部用，不是公開介面。開發板 ↔ server 的位元組排列（M2 spec「暫定編碼」）：
// server 組定出格式後只改 wire.cpp
namespace dev_board::link::wire {

Datagram encode(const BoardMessage& message);
Datagram encode(const ServerMessage& message);
// 解不出來（長度不對、不認得的訊息種類或代碼、不是這個方向的種類）回空的：網路收到的資料，不是呼叫端的錯（C-1）
std::optional<BoardMessage> decode_board_message(const Datagram& datagram);
std::optional<ServerMessage> decode_server_message(const Datagram& datagram);

}  // namespace dev_board::link::wire
