#pragma once

#include <cstddef>
#include <cstdint>
#include <variant>
#include <vector>

#include "core/decision_core.h"

// link 內部用，不是公開介面：PX4 送來的 MAVLink datagram 轉成核心的姿態、位置（§4、§5）
namespace dev_board::link::px4 {

using Sample = std::variant<Attitude, Position>;

// 一個 datagram 裡可能有好幾則 MAVLink 訊息（PX4 會把幾則湊成一個 UDP 封包送）。
// 只取 ATTITUDE、LOCAL_POSITION_NED，依收到的順序回傳；其他訊息、CRC 錯的、切到一半的都不回
std::vector<Sample> parse(const std::uint8_t* data, std::size_t size);

}  // namespace dev_board::link::px4
