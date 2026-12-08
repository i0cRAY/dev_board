#include "dev_board/depth_connection.h"

#include <arpa/inet.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <vector>

namespace dev_board {

namespace {

// §4：斷線時每 1 秒重連一次（spec 寫死，不在 §11 的參數裡）
constexpr std::chrono::milliseconds kReconnectPeriodMs{1000};

}  // namespace

DepthConnection::DepthConnection(const Config::Network& network, const Config::Timing& timing)
    : name_(network.depth_host + ":" + std::to_string(network.depth_port)),
      connect_timeout_(std::chrono::milliseconds(timing.tcp_connect_timeout_ms)),
      recv_timeout_(std::chrono::milliseconds(timing.tcp_recv_timeout_ms)) {
    address_.sin_family = AF_INET;
    address_.sin_port = htons(static_cast<std::uint16_t>(network.depth_port));
    if (inet_pton(AF_INET, network.depth_host.c_str(), &address_.sin_addr) != 1) {
        throw std::runtime_error("network.depth_host: not an IPv4 address: " + network.depth_host);
    }
}

DepthConnection::~DepthConnection() {
    if (fd_ >= 0) {
        close(fd_);
    }
}

pollfd DepthConnection::poll_entry() const {
    switch (state_) {
        case State::idle: return pollfd{-1, 0, 0};
        // 非阻塞 connect 完成（成功或失敗）時 socket 變成可寫
        case State::connecting: return pollfd{fd_, POLLOUT, 0};
        case State::connected: return pollfd{fd_, POLLIN, 0};
    }
    return pollfd{-1, 0, 0};
}

DepthConnection::Clock::time_point DepthConnection::deadline() const {
    switch (state_) {
        case State::idle: return next_attempt_;
        case State::connecting: return attempt_at_ + connect_timeout_;
        case State::connected: return received_at_ + recv_timeout_;
    }
    return next_attempt_;
}

void DepthConnection::service(short revents, Clock::time_point now, link::BoardLink& board) {
    switch (state_) {
        case State::idle:
            if (now >= next_attempt_) {
                start_connect(now, board);
            }
            return;
        case State::connecting:
            if (revents != 0) {
                finish_connect(now, board);
            } else if (now >= attempt_at_ + connect_timeout_) {
                drop(now, board, "connect timed out");
            }
            return;
        case State::connected:
            if (revents != 0) {
                receive(now, board);
            }
            // §4 recv 逾時：網路線被拔掉時 TCP 不會馬上報錯，太久沒收到資料就斷線重連
            if (state_ == State::connected && now >= received_at_ + recv_timeout_) {
                drop(now, board, "no data for " + std::to_string(recv_timeout_ / std::chrono::milliseconds(1)) +
                                     " ms");
            }
            return;
    }
}

void DepthConnection::start_connect(Clock::time_point now, link::BoardLink& board) {
    attempt_at_ = now;
    fd_ = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd_ < 0) {
        drop(now, board, std::string("socket: ") + std::strerror(errno));
        return;
    }
    state_ = State::connecting;
    if (connect(fd_, reinterpret_cast<const sockaddr*>(&address_), sizeof(address_)) == 0) {
        finish_connect(now, board);  // localhost 可能馬上連上
    } else if (errno != EINPROGRESS) {
        drop(now, board, std::string("connect: ") + std::strerror(errno));
    }
}

void DepthConnection::finish_connect(Clock::time_point now, link::BoardLink& board) {
    int error = 0;
    socklen_t length = sizeof(error);
    if (getsockopt(fd_, SOL_SOCKET, SO_ERROR, &error, &length) != 0) {
        error = errno;
    }
    if (error != 0) {
        drop(now, board, std::string("connect: ") + std::strerror(error));
        return;
    }
    state_ = State::connected;
    received_at_ = now;
    reported_failure_ = false;
    board.on_tcp_connected(now);
    std::printf("depth: connected to %s\n", name_.c_str());
    std::fflush(stdout);
}

void DepthConnection::receive(Clock::time_point now, link::BoardLink& board) {
    // §4：把 socket 裡收得到的全部讀完再一起交給 link，link 只把最新一幀交給核心。
    // 「收得到的」是開始讀的這一刻已經在 socket 裡的：對方送得比這裡讀得快時，一直讀到 EAGAIN 會出不了迴圈，
    // 時間前進和 heartbeat 都輪不到，記憶體也沒有上限（M2 03 QA S13）。最多就是 socket 的接收緩衝那麼大
    int available = 0;
    if (ioctl(fd_, FIONREAD, &available) != 0) {
        drop(now, board, std::string("ioctl FIONREAD: ") + std::strerror(errno));
        return;
    }
    // 0 時也讀一次：poll 說可讀卻沒有資料，是對方關掉或出錯
    std::vector<std::uint8_t> bytes(std::max(static_cast<std::size_t>(available), std::size_t{1}));
    std::size_t size = 0;
    while (size < bytes.size()) {
        const ssize_t got = recv(fd_, bytes.data() + size, bytes.size() - size, 0);
        if (got > 0) {
            size += static_cast<std::size_t>(got);
            continue;
        }
        if (got == 0) {
            drop(now, board, "closed by peer");
            return;
        }
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            break;
        }
        if (errno != EINTR) {
            drop(now, board, std::string("recv: ") + std::strerror(errno));
            return;
        }
    }
    if (size == 0) {
        return;
    }
    received_at_ = now;
    if (board.on_tcp_bytes(bytes.data(), size, now).reconnect) {
        drop(now, board, "corrupt frame header (payload_size or size does not match camera.depth)");
    }
}

void DepthConnection::drop(Clock::time_point now, link::BoardLink& board, const std::string& reason) {
    const bool was_connected = state_ == State::connected;
    if (fd_ >= 0) {
        close(fd_);
        fd_ = -1;
    }
    state_ = State::idle;
    // 兩次 connect 至少隔 1 秒；連上很久之後才斷的，馬上重連
    next_attempt_ = std::max(attempt_at_ + kReconnectPeriodMs, now);
    if (was_connected) {
        board.on_tcp_disconnected(now);
    }
    if (was_connected || !reported_failure_) {
        std::printf("depth: %s %s: %s, retrying every %lld ms\n", was_connected ? "lost" : "cannot reach",
                    name_.c_str(), reason.c_str(), static_cast<long long>(kReconnectPeriodMs.count()));
        std::fflush(stdout);
        reported_failure_ = true;
    }
}

}  // namespace dev_board
