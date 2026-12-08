#include "link/board_link.h"

#include <algorithm>
#include <chrono>
#include <limits>

#include "link/wire.h"

namespace dev_board::link {

namespace {

// §9.2 heartbeat 1 Hz
constexpr std::chrono::milliseconds kHeartbeatPeriodMs{1000};

// §9.2 fps 數「最近 1 秒」的幀
constexpr std::chrono::milliseconds kFpsWindowMs{1000};

}  // namespace

BoardLink::BoardLink(const Config& config, std::uint32_t session_id)
    : core_(config), depth_(config.camera.depth), session_id_(session_id) {}

TcpOutcome BoardLink::on_tcp_bytes(const std::uint8_t* data, std::size_t size, Now now) {
    const depth::Reader::Read read = depth_.feed(data, size);
    // §9.2 fps：最近 1 秒從 TCP 切出的幀數，被丟掉的舊幀也算（M2 spec「heartbeat」）
    frames_at_.insert(frames_at_.end(), static_cast<std::size_t>(read.frames), now);
    if (read.newest) {
        // §9.1 timestamp：最後一次已知的 sim time
        sim_time_ms_ = read.newest->timestamp_ms;
        // 核心回的高度等 M2 04 再送給 server
        core_.on_depth(*read.newest, now);
    }
    return {read.corrupt, read.frames};
}

void BoardLink::on_tcp_disconnected(Now) { depth_.reset(); }

void BoardLink::on_tcp_connected(Now) { depth_.reset(); }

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
    // 剛好 1 秒前的不算：每秒穩定 N 幀時數到的是 N
    while (!frames_at_.empty() && now - frames_at_.front() >= kFpsWindowMs) {
        frames_at_.pop_front();
    }
    // 暫定編碼的 fps 是 u16：超過上限送上限，不繞回小的數字
    const auto fps = static_cast<std::uint16_t>(
        std::min<std::size_t>(frames_at_.size(), std::numeric_limits<std::uint16_t>::max()));
    const BoardMessage heartbeat{{session_id_, seq_++, sim_time_ms_}, Heartbeat{state, fps}};
    return {wire::encode(heartbeat)};
}

}  // namespace dev_board::link
