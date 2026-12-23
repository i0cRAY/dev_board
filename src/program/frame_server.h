#pragma once

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

// 回放程式和橋接程式共用的深度 TCP server。只搬位元組，不知道幀的格式。
// 只用在有 main 的程式，函式庫不用（CODING_STANDARDS A-1）。橋接程式也要用時從回放程式抽出來（M6 02）
namespace dev_board::program {

namespace detail {
inline std::string peer_name(const sockaddr_in& address) {
    char host[INET_ADDRSTRLEN] = {};
    inet_ntop(AF_INET, &address.sin_addr, host, sizeof(host));
    return std::string(host) + ":" + std::to_string(ntohs(address.sin_port));
}
}  // namespace detail

// 深度的 TCP server（§4 送出端）：只服務最新的一條連線，只留最新一幀
class FrameServer {
public:
    using Clock = std::chrono::steady_clock;
    using Bytes = std::vector<std::uint8_t>;

    explicit FrameServer(int port) {
        listen_fd_ = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (listen_fd_ < 0) {
            throw std::runtime_error(std::string("socket: ") + std::strerror(errno));
        }
        // 重啟程式時不用等舊連線的 TIME_WAIT 結束（manual-tests 2.14）
        const int on = 1;
        setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_port = htons(static_cast<std::uint16_t>(port));
        address.sin_addr.s_addr = htonl(INADDR_ANY);
        if (bind(listen_fd_, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0 ||
            listen(listen_fd_, 1) != 0) {
            const std::string reason = std::strerror(errno);
            close(listen_fd_);
            throw std::runtime_error("listen on TCP port " + std::to_string(port) + ": " + reason);
        }
    }
    ~FrameServer() {
        close_client();
        close(listen_fd_);
    }
    FrameServer(const FrameServer&) = delete;
    FrameServer& operator=(const FrameServer&) = delete;

    // §4：上一幀還沒送完時，新來的幀直接取代等待中的幀，不排隊。送到一半的那一幀照樣送完，串流才不會錯亂
    void offer(Bytes frame) { waiting_ = std::move(frame); }

    // 播錄檔用：每一幀都照順序送，不丟（錄檔裡的幀間隔就是當時收到的間隔）。沒有連線時丟掉，就像當時開發板沒連上
    void enqueue(Bytes frame) {
        if (client_fd_ >= 0) {
            queued_.push_back(std::move(frame));
            ++frames_enqueued_;
        }
    }
    bool has_client() const { return client_fd_ >= 0; }
    // 排著的幀都送完了
    bool drained() const { return queued_.empty() && sent_ == sending_.size(); }
    std::size_t frames_enqueued() const { return frames_enqueued_; }

    // 等到 until 或有 socket 事件，然後收新連線、送資料
    void serve(Clock::time_point until) {
        pollfd fds[2] = {{listen_fd_, POLLIN, 0}, {client_fd_, POLLIN, 0}};
        if (client_fd_ >= 0 && (sent_ < sending_.size() || waiting_ || !queued_.empty())) {
            fds[1].events |= POLLOUT;
        }
        const auto wait = std::chrono::ceil<std::chrono::milliseconds>(until - Clock::now());
        const int count = poll(fds, 2, static_cast<int>(std::max<std::chrono::milliseconds::rep>(wait.count(), 0)));
        if (count < 0 && errno != EINTR) {
            std::fprintf(stderr, "poll: %s\n", std::strerror(errno));
        }
        if (count <= 0) {
            return;
        }
        if (fds[0].revents & POLLIN) {
            accept_client();
        } else if (fds[1].revents & (POLLIN | POLLERR | POLLHUP)) {
            check_closed();
        }
        if (client_fd_ >= 0) {
            send_frames();
        }
    }

private:
    // §4：收到新連線就關掉舊的，只服務最新的一個（拔線時不知道舊連線已經斷了）
    void accept_client() {
        sockaddr_in peer{};
        socklen_t length = sizeof(peer);
        const int fd = accept4(listen_fd_, reinterpret_cast<sockaddr*>(&peer), &length, SOCK_NONBLOCK | SOCK_CLOEXEC);
        if (fd < 0) {
            if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                std::fprintf(stderr, "accept: %s\n", std::strerror(errno));
            }
            return;
        }
        if (client_fd_ >= 0) {
            std::printf("closing old connection %s\n", client_name_.c_str());
            close_client();
        }
        // §4：socket 設 TCP_NODELAY，幀不會被 Nagle 卡住
        const int on = 1;
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &on, sizeof(on));
        client_fd_ = fd;
        client_name_ = detail::peer_name(peer);
        std::printf("connected: %s\n", client_name_.c_str());
        std::fflush(stdout);
    }

    // 開發板只收不送：可讀時不是對方關掉就是出錯
    void check_closed() {
        std::uint8_t ignored[256];
        const ssize_t got = recv(client_fd_, ignored, sizeof(ignored), 0);
        if (got == 0 || (got < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
            std::printf("disconnected: %s\n", client_name_.c_str());
            std::fflush(stdout);
            close_client();
        }
    }

    void send_frames() {
        while (client_fd_ >= 0) {
            if (sent_ == sending_.size()) {
                if (!queued_.empty()) {
                    sending_ = std::move(queued_.front());
                    queued_.pop_front();
                } else if (waiting_) {
                    sending_ = std::move(*waiting_);
                    waiting_.reset();
                } else {
                    return;
                }
                sent_ = 0;
            }
            const ssize_t sent = send(client_fd_, sending_.data() + sent_, sending_.size() - sent_, MSG_NOSIGNAL);
            if (sent >= 0) {
                sent_ += static_cast<std::size_t>(sent);
            } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
                return;
            } else if (errno != EINTR) {
                std::printf("disconnected: %s (%s)\n", client_name_.c_str(), std::strerror(errno));
                std::fflush(stdout);
                close_client();
            }
        }
    }

    // 送到一半的幀屬於舊連線，丟掉；新連線從下一個完整的幀開始
    void close_client() {
        if (client_fd_ >= 0) {
            close(client_fd_);
            client_fd_ = -1;
        }
        sending_.clear();
        queued_.clear();
        sent_ = 0;
    }

    int listen_fd_ = -1;
    int client_fd_ = -1;
    std::string client_name_;
    Bytes sending_;  // 正在送的幀
    std::size_t sent_ = 0;  // sending_ 已經送出的 bytes
    std::optional<Bytes> waiting_;  // 等著送的最新一幀
    std::deque<Bytes> queued_;      // 播錄檔時排著、一幀都不丟的幀
    std::size_t frames_enqueued_ = 0;
};

}  // namespace dev_board::program
