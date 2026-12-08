#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "core/config.h"
#include "core/decision_core.h"
#include "link/depth_tcp.h"
#include "program/stop_signal.h"
#include "synthetic/synthetic_depth.h"

// 回放程式：沒有 Gazebo 時代替橋接程式，當 TCP server 送合成深度（M2 spec「模組」、§4）。
// 現在只有平地 3 m 的場景、30 FPS；場景、FPS、MAVLink 在 M2 04、07 加
namespace {

using Clock = std::chrono::steady_clock;
using Bytes = std::vector<std::uint8_t>;

// 相機 FPS（§4 約 30 FPS）
constexpr int kFramesPerSecond = 30;
// 平地 3 m（manual-tests 的 M2 一節）
constexpr double kHoverHeightM = 3.0;

std::string peer_name(const sockaddr_in& address) {
    char host[INET_ADDRSTRLEN] = {};
    inet_ntop(AF_INET, &address.sin_addr, host, sizeof(host));
    return std::string(host) + ":" + std::to_string(ntohs(address.sin_port));
}

// 深度的 TCP server（§4 送出端）：只服務最新的一條連線，只留最新一幀
class FrameServer {
public:
    explicit FrameServer(int port) {
        listen_fd_ = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (listen_fd_ < 0) {
            throw std::runtime_error(std::string("socket: ") + std::strerror(errno));
        }
        // 重啟回放程式時不用等舊連線的 TIME_WAIT 結束（manual-tests 2.14）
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

    // 等到 until 或有 socket 事件，然後收新連線、送資料
    void serve(Clock::time_point until) {
        pollfd fds[2] = {{listen_fd_, POLLIN, 0}, {client_fd_, POLLIN, 0}};
        if (client_fd_ >= 0 && (!sending_.empty() || waiting_)) {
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
        client_name_ = peer_name(peer);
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
                if (!waiting_) {
                    return;
                }
                sending_ = std::move(*waiting_);
                waiting_.reset();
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
        sent_ = 0;
    }

    int listen_fd_ = -1;
    int client_fd_ = -1;
    std::string client_name_;
    Bytes sending_;  // 正在送的幀
    std::size_t sent_ = 0;  // sending_ 已經送出的 bytes
    std::optional<Bytes> waiting_;  // 等著送的最新一幀
};

void run(const dev_board::Config& config) {
    dev_board::synthetic::Pose pose;
    pose.down_m = -kHoverHeightM;
    const std::vector<std::uint16_t> depth_mm =
        dev_board::synthetic::synthesize_depth(dev_board::synthetic::Scene{}, config.camera, pose);
    const dev_board::Intrinsics& k = config.camera.depth;
    FrameServer server(config.network.depth_port);
    std::printf("listening on TCP port %d, flat ground %.1f m at %d FPS\n", config.network.depth_port, kHoverHeightM,
                kFramesPerSecond);
    std::fflush(stdout);

    // sim time 從啟動算起（毫秒）；幀照時間表排，落後超過一幀就從現在重排，不連續補
    const auto period = std::chrono::duration_cast<Clock::duration>(std::chrono::seconds(1)) / kFramesPerSecond;
    const Clock::time_point start = Clock::now();
    Clock::time_point next_frame = start;
    std::uint32_t frame_id = 0;
    while (!dev_board::program::stop_requested()) {
        const Clock::time_point now = Clock::now();
        if (now >= next_frame) {
            // 用排定的時間，幀時間的間隔跟相機一樣固定
            const auto sim_time_ms = std::chrono::duration_cast<std::chrono::milliseconds>(next_frame - start).count();
            server.offer(dev_board::link::encode_depth_frame(
                dev_board::DepthFrame{frame_id++, static_cast<std::uint64_t>(sim_time_ms), k.width, k.height, depth_mm}));
            next_frame += period;
            if (next_frame <= now) {
                next_frame = now + period;
            }
        }
        server.serve(next_frame);
    }
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: %s <config.json>\n", argv[0]);
        return 2;
    }
    dev_board::program::handle_stop_signals();
    try {
        run(dev_board::load_config(argv[1]));
    } catch (const dev_board::ConfigError& error) {
        std::fprintf(stderr, "config error: %s\n", error.what());
        return 1;
    } catch (const std::runtime_error& error) {
        std::fprintf(stderr, "error: %s\n", error.what());
        return 1;
    }
    return 0;
}
