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
#include <iterator>
#include <vector>

namespace dev_board {

namespace {

// §4：斷線時每 1 秒重連一次（spec 寫死，不在 §11 的參數裡）
constexpr std::chrono::milliseconds kReconnectPeriodMs{1000};

}  // namespace

DepthConnection::DepthConnection(const Config& config)
    : name_(config.network.depth_host + ":" + std::to_string(config.network.depth_port)),
      expected_(config.camera.depth),
      connect_timeout_(std::chrono::milliseconds(config.timing.tcp_connect_timeout_ms)),
      recv_timeout_(std::chrono::milliseconds(config.timing.tcp_recv_timeout_ms)) {
    const Config::Network& network = config.network;
    address_.sin_family = AF_INET;
    address_.sin_port = htons(static_cast<std::uint16_t>(network.depth_port));
    // load_config 已經確認是 IPv4 位址（A-6）
    inet_pton(AF_INET, network.depth_host.c_str(), &address_.sin_addr);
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

std::vector<link::Datagram> DepthConnection::service(short revents, Clock::time_point now, link::BoardLink& board) {
    std::vector<link::Datagram> to_server;
    switch (state_) {
        case State::idle:
            if (now >= next_attempt_) {
                start_connect(now, board);
            }
            break;
        case State::connecting:
            if (revents != 0) {
                finish_connect(now, board);
            } else if (now >= attempt_at_ + connect_timeout_) {
                drop(now, board, "connect timed out");
            }
            break;
        case State::connected:
            if (revents != 0) {
                receive(now, board, to_server);
            }
            // §4 recv 逾時：網路線被拔掉時 TCP 不會馬上報錯，太久沒收到資料就斷線重連
            if (state_ == State::connected && now >= received_at_ + recv_timeout_) {
                drop(now, board, "no data for " + std::to_string(recv_timeout_ / std::chrono::milliseconds(1)) +
                                     " ms");
            }
            break;
    }
    return to_server;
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
    board.on_tcp_connected(now);
    if (printed_failures_.empty()) {
        print_connected();
    }
}

void DepthConnection::print_connected() const {
    std::printf("depth: connected to %s\n", name_.c_str());
    std::fflush(stdout);
}

void DepthConnection::receive(Clock::time_point now, link::BoardLink& board, std::vector<link::Datagram>& to_server) {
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
    link::TcpOutcome outcome = board.on_tcp_bytes(bytes.data(), size, now);
    // 錯亂的表頭前面已經切出的幀照算（link），它們的高度照樣送
    to_server.insert(to_server.end(), std::make_move_iterator(outcome.to_server.begin()),
                     std::make_move_iterator(outcome.to_server.end()));
    if (outcome.reconnect()) {
        // 現在要重連只有表頭錯亂一種原因，corrupt_header 一定有值；reconnect() 加了別的原因時這裡要分開處理
        drop(now, board, "corrupt frame header", describe_corrupt(*outcome.corrupt_header));
        return;
    }
    // 失敗之後第一次切出完整的一幀：這時才算恢復，印一次。只收到半個表頭還不算，後半段可能是錯亂的
    if (outcome.frames > 0 && !printed_failures_.empty()) {
        printed_failures_.clear();
        print_connected();
    }
}

// M2 03 的決定：表頭錯亂的原因要看開發板程式印出的訊息，所以收到的和設定檔的尺寸都印
std::string DepthConnection::describe_corrupt(const link::DepthHeader& header) const {
    return "got " + std::to_string(header.width) + "x" + std::to_string(header.height) +
           " payload_size " + std::to_string(header.payload_size) + ", camera.depth is " +
           std::to_string(expected_.width) + "x" + std::to_string(expected_.height) + " payload_size " +
           std::to_string(link::depth_payload_bytes(expected_.width, expected_.height));
}

void DepthConnection::drop(Clock::time_point now, link::BoardLink& board, const std::string& reason,
                           const std::string& detail) {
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
    // 印過的原因就不再印：連不上、或每次連上都錯亂時，每秒重連不洗版（M2 03 review A1）。兩種原因輪流出現
    // （connect 逾時和 No route to host）也各只印一次（review 第二輪複審 A1）。表頭的尺寸放在 detail、不算進原因：
    // 每次送來的數值都不同的來源也只印一次，記住的原因也不會一直變多（review 第三輪複審 A1）。
    // 沒印過的就印：先印過「連不上」之後才連上錯亂的來源，錯亂的原因照樣看得到（M2 03 O1，QA N1）
    const std::string failure = std::string(was_connected ? "lost " : "cannot reach ") + name_ + ": " + reason;
    if (printed_failures_.insert(failure).second) {
        const std::string line = "depth: " + failure + (detail.empty() ? "" : ": " + detail) + ", retrying every " +
                                 std::to_string(kReconnectPeriodMs.count()) + " ms";
        std::printf("%s\n", line.c_str());
        std::fflush(stdout);
    }
}

}  // namespace dev_board
