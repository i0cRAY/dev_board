#pragma once

#include <optional>
#include <variant>
#include <vector>

#include "link/messages.h"
#include "link/server_link.h"

// link 的測試共用的小工具
namespace test_support {

// 送出的 datagram 裡的 heartbeat（server 端 link 解得出來、種類是 heartbeat 的），照原本的順序。
// 時間前進也會送 height（M2 04），算 heartbeat 的頻率時只看這些
inline std::vector<dev_board::link::Datagram> heartbeats(const std::vector<dev_board::link::Datagram>& sent) {
    std::vector<dev_board::link::Datagram> found;
    for (const dev_board::link::Datagram& datagram : sent) {
        const std::optional<dev_board::link::BoardMessage> message = dev_board::link::ServerLink{}.on_datagram(datagram);
        if (message && std::holds_alternative<dev_board::link::Heartbeat>(message->payload)) {
            found.push_back(datagram);
        }
    }
    return found;
}

}  // namespace test_support
