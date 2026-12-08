#pragma once

#include <poll.h>
#include <netinet/in.h>

#include <chrono>
#include <set>
#include <string>
#include <vector>

#include "core/config.h"
#include "link/board_link.h"
#include "link/depth_tcp.h"

namespace dev_board {

// 深度的 TCP 連線（dev_board_spec.md §4）：開發板主動連橋接程式或回放程式。
// connect 逾時 timing.tcp_connect_timeout_ms、recv 逾時 timing.tcp_recv_timeout_ms，斷線時每 1 秒重連一次。
// 收到的位元組、斷線、重連成功都交給開發板端 link；link 說資料錯亂時斷線重連。
// 不開執行緒：主程式的 poll 迴圈用 poll_entry() 等它的 socket，醒來後呼叫 service()
class DepthConnection {
public:
    using Clock = std::chrono::steady_clock;

    explicit DepthConnection(const Config& config);
    ~DepthConnection();
    DepthConnection(const DepthConnection&) = delete;
    DepthConnection& operator=(const DepthConnection&) = delete;

    // poll 要等的 socket 和事件；還沒開 socket 時 fd 是 -1（poll 會跳過）
    pollfd poll_entry() const;
    // 下一次要處理的時間：重連、connect 逾時或 recv 逾時。主程式 poll 最多等到這時候
    Clock::time_point deadline() const;
    // 每次 poll 回來都呼叫：revents 是 poll_entry() 那一格的結果（逾時是 0）。
    // 回傳 link 這次要送給 server 的 datagram（收到的深度幀算出的高度），依序送出
    std::vector<link::Datagram> service(short revents, Clock::time_point now, link::BoardLink& board);

private:
    enum class State { idle, connecting, connected };

    void start_connect(Clock::time_point now, link::BoardLink& board);
    void finish_connect(Clock::time_point now, link::BoardLink& board);
    void receive(Clock::time_point now, link::BoardLink& board, std::vector<link::Datagram>& to_server);
    // 連線中斷（或 connect 失敗）：關掉 socket，排下一次重連。
    // reason 是固定的幾種原因（印過的不再印），detail 是跟著印出來、但不算進「印過沒」的數值，例如表頭的尺寸
    void drop(Clock::time_point now, link::BoardLink& board, const std::string& reason,
              const std::string& detail = std::string());
    void print_connected() const;
    std::string describe_corrupt(const link::DepthHeader& header) const;

    sockaddr_in address_{};
    std::string name_;  // host:port，印訊息用
    Intrinsics expected_;  // 設定檔的 camera.depth，表頭錯亂時印出來對照
    Clock::duration connect_timeout_;
    Clock::duration recv_timeout_;
    State state_ = State::idle;
    int fd_ = -1;
    Clock::time_point attempt_at_{};    // 最近一次開始 connect 的時間
    Clock::time_point next_attempt_{};  // idle 時下一次 connect 的時間
    Clock::time_point received_at_{};   // connected 時最後收到資料（或連上）的時間
    // 上次切出完整的一幀之後印過的失敗原因（「lost／cannot reach」＋reason，不含 detail，所以種類有限）。
    // 印過的不再印、不是空的時連上也不印，切出完整的一幀時清空並印一次「連上」
    std::set<std::string> printed_failures_;
};

}  // namespace dev_board
