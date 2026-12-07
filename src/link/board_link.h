#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "core/config.h"
#include "core/decision_core.h"
#include "link/messages.h"

namespace dev_board::link {

// 開發板端的通訊邏輯：拿掉 socket 的開發板程式（M2 spec「模組」）。事件進、要送給 server 的 datagram 出。
// 跟核心一樣不開 socket、不讀時鐘，「現在」由呼叫端帶進來（CODING_STANDARDS A-1、A-2）
class BoardLink {
public:
    // session_id 是開發板程式這次啟動隨機產生的（§9.1）
    BoardLink(const Config& config, std::uint32_t session_id);

    // 時間前進。核心要求至少每 timing.interpolation_max_ms 呼叫一次（decision_core.h），
    // now 不能比上一次小。回傳要送給 server 的 datagram，依序送出
    std::vector<Datagram> on_tick(Now now);

private:
    DecisionCore core_;
    std::uint32_t session_id_;
    std::uint32_t seq_ = 0;  // 下一則訊息的 seq，所有種類共用一個（§9.1 每個發送端各自遞增）
    std::optional<Now> next_heartbeat_;  // 下一則 heartbeat 最早的時間；還沒送過是空的
};

}  // namespace dev_board::link
