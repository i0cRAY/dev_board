#pragma once

#include <chrono>

// 開發板端和 server 端 link 共用的重送規則（dev_board_spec.md §9.1）
namespace dev_board::link {

// §9.1：請求、結果 300 ms 內沒收到 ack 就重送，最多 3 次
constexpr std::chrono::milliseconds kResendPeriodMs{300};
constexpr int kMaxResends = 3;

}  // namespace dev_board::link
