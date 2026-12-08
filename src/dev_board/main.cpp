#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <random>
#include <stdexcept>
#include <string>

#include "core/config.h"
#include "dev_board/depth_connection.h"
#include "link/board_link.h"
#include "program/stop_signal.h"

// 開發板程式：讀設定檔、開 socket、單執行緒 poll 迴圈（M2 spec Q2）。通訊的邏輯都在 link，這裡只搬位元組
namespace {

using Clock = std::chrono::steady_clock;

// M2 spec「模組」：每 50 ms 時間前進一次
constexpr std::chrono::milliseconds kTickPeriodMs{50};

// §9.1：每次啟動隨機產生
std::uint32_t random_session_id() {
    std::random_device device;
    return std::uniform_int_distribution<std::uint32_t>{}(device);
}

// 送給 server 的 UDP socket（§9.1）
class ServerSocket {
public:
    explicit ServerSocket(const dev_board::Config::Network& network) {
        address_.sin_family = AF_INET;
        address_.sin_port = htons(static_cast<std::uint16_t>(network.server_port));
        if (inet_pton(AF_INET, network.server_host.c_str(), &address_.sin_addr) != 1) {
            throw std::runtime_error("network.server_host: not an IPv4 address: " + network.server_host);
        }
        fd_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (fd_ < 0) {
            throw std::runtime_error(std::string("socket: ") + std::strerror(errno));
        }
    }
    ~ServerSocket() { close(fd_); }
    ServerSocket(const ServerSocket&) = delete;
    ServerSocket& operator=(const ServerSocket&) = delete;

    // UDP 送不出去就算了（§9.1），但印出來
    void send(const dev_board::link::Datagram& datagram) const {
        const ssize_t sent = sendto(fd_, datagram.data(), datagram.size(), 0,
                                    reinterpret_cast<const sockaddr*>(&address_), sizeof(address_));
        if (sent < 0) {
            std::fprintf(stderr, "sendto server: %s\n", std::strerror(errno));
        }
    }

private:
    int fd_ = -1;
    sockaddr_in address_{};
};

void run(const dev_board::Config& config) {
    const std::uint32_t session_id = random_session_id();
    const ServerSocket server(config.network);
    dev_board::DepthConnection depth(config.network, config.timing);
    dev_board::link::BoardLink board(config, session_id);
    // 核心要求至少每 timing.interpolation_max_ms 時間前進一次（decision_core.h），設得比 50 ms 小時照它
    const Clock::duration tick_period =
        std::min<Clock::duration>(kTickPeriodMs, std::chrono::milliseconds(config.timing.interpolation_max_ms));
    std::printf("session_id %u, sending to server %s:%d, depth from %s:%d\n", session_id,
                config.network.server_host.c_str(), config.network.server_port, config.network.depth_host.c_str(),
                config.network.depth_port);
    std::fflush(stdout);

    Clock::time_point next_tick = Clock::now();
    while (!dev_board::program::stop_requested()) {
        const Clock::time_point now = Clock::now();
        if (now >= next_tick) {
            for (const dev_board::link::Datagram& datagram : board.on_tick(now)) {
                server.send(datagram);
            }
            // 照原本的時間表排；落後超過一個週期就從現在重排，不連續補
            next_tick += tick_period;
            if (next_tick <= now) {
                next_tick = now + tick_period;
            }
        }
        // 同時等 TCP 深度和下一次時間前進（M2 spec Q2 單執行緒 poll）
        pollfd ready = depth.poll_entry();
        const auto wait =
            std::chrono::ceil<std::chrono::milliseconds>(std::min(next_tick, depth.deadline()) - Clock::now());
        const int count = poll(&ready, 1, static_cast<int>(std::max<std::chrono::milliseconds::rep>(wait.count(), 0)));
        if (count < 0 && errno != EINTR) {
            std::fprintf(stderr, "poll: %s\n", std::strerror(errno));
        }
        depth.service(count > 0 ? ready.revents : 0, Clock::now(), board);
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
