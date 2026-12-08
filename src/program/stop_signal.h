#pragma once

#include <csignal>

// 各支程式（開發板程式、回放程式、假 server）共用：Ctrl-C、kill 時讓主迴圈結束。
// 只用在有 main 的程式，函式庫不用（CODING_STANDARDS A-1）
namespace dev_board::program {

namespace detail {
inline volatile std::sig_atomic_t g_stop = 0;
inline void request_stop(int) { g_stop = 1; }
}  // namespace detail

// SIGINT、SIGTERM 時 stop_requested() 變成 true。不設 SA_RESTART：正在等的 poll、recv 會被中斷（EINTR），
// 迴圈馬上回頭看 stop_requested()
inline void handle_stop_signals() {
    struct sigaction action {};
    action.sa_handler = detail::request_stop;
    sigemptyset(&action.sa_mask);
    sigaction(SIGINT, &action, nullptr);
    sigaction(SIGTERM, &action, nullptr);
}

inline bool stop_requested() { return detail::g_stop != 0; }

}  // namespace dev_board::program
