#include "link/board_link.h"

#include <chrono>

#include "link/wire.h"

namespace dev_board::link {

namespace {

// §9.2 heartbeat 1 Hz
constexpr std::chrono::milliseconds kHeartbeatPeriodMs{1000};

}  // namespace

BoardLink::BoardLink(const Config& config, std::uint32_t session_id) : core_(config), session_id_(session_id) {}

std::vector<Datagram> BoardLink::on_tick(Now now) {
    const Results results = core_.on_tick(now);
    if (next_heartbeat_ && now < *next_heartbeat_) {
        return {};
    }
    // 從上一次排定的時間往後排：時間前進每次晚一點時，間隔不會跟著變長。
    // 時間前進中斷超過一個週期時從現在重排，不補送
    next_heartbeat_ = next_heartbeat_ ? *next_heartbeat_ + kHeartbeatPeriodMs : now + kHeartbeatPeriodMs;
    if (*next_heartbeat_ <= now) {
        next_heartbeat_ = now + kHeartbeatPeriodMs;
    }
    // §9.2 heartbeat 的 state：核心在狀態不是 ok 時一定回 Height{null, state}，沒回高度就是 ok（decision_core.h）
    const DataState state = results.height ? results.height->state : DataState::ok;
    // timestamp：sim time 只來自深度幀和 PX4（§9.1），收這兩種輸入之前（M2 03、04）都是沒有值。
    // fps：最近 1 秒從 TCP 切出的幀數（§9.2），收 TCP 之前（M2 03）是 0
    const BoardMessage heartbeat{{session_id_, seq_++, std::nullopt}, Heartbeat{state, 0}};
    return {wire::encode(heartbeat)};
}

}  // namespace dev_board::link
