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
#include <utility>
#include <vector>

#include "core/config.h"
#include "dev_board/depth_connection.h"
#include "link/board_link.h"
#include "program/stop_signal.h"

// 開發板程式：讀設定檔、開 socket、單執行緒 poll 迴圈（M2 spec Q2）。通訊的邏輯都在 link，這裡只搬位元組。
// MAVLink 只收不送（§4）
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
        // load_config 已經確認是 IPv4 位址（A-6）
        inet_pton(AF_INET, network.server_host.c_str(), &address_.sin_addr);
        fd_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (fd_ < 0) {
            throw std::runtime_error(std::string("socket: ") + std::strerror(errno));
        }
    }
    ~ServerSocket() { close(fd_); }
    ServerSocket(const ServerSocket&) = delete;
    ServerSocket& operator=(const ServerSocket&) = delete;

    // UDP 送不出去就算了（§9.1），但印出來。height 每次時間前進都送（M2 04），一直送不出去時每秒會印
    // 20～50 行：失敗時只印一次，送成功之後再失敗才再印（M2 04 review A1，回放程式送 MAVLink 也這樣）
    void send(const dev_board::link::Datagram& datagram) {
        const ssize_t sent = sendto(fd_, datagram.data(), datagram.size(), 0,
                                    reinterpret_cast<const sockaddr*>(&address_), sizeof(address_));
        if (sent < 0 && !failing_) {
            std::fprintf(stderr, "sendto server: %s\n", std::strerror(errno));
        }
        failing_ = sent < 0;
    }

private:
    int fd_ = -1;
    sockaddr_in address_{};
    bool failing_ = false;
};

// 一個 datagram 最多 MAVLink 2 的一則 280 bytes，PX4 會把幾則湊成一個 UDP 封包：收的緩衝留到 UDP 的上限，
// 不會把湊起來的封包截斷
constexpr std::size_t kMavlinkBufferBytes = 65536;
// 一次醒來最多收幾個 MAVLink datagram：送得很快時也輪得到時間前進和深度（PX4 每秒約 130 則）
constexpr int kMavlinkBatch = 64;

// 收 PX4 MAVLink 的 UDP socket，綁設定檔的 mavlink_port。只收不送（§4、M2 spec Q8）
class MavlinkSocket {
public:
    explicit MavlinkSocket(int port) : buffer_(kMavlinkBufferBytes) {
        fd_ = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fd_ < 0) {
            throw std::runtime_error(std::string("socket: ") + std::strerror(errno));
        }
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_port = htons(static_cast<std::uint16_t>(port));
        address.sin_addr.s_addr = htonl(INADDR_ANY);
        if (bind(fd_, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0) {
            const std::string reason = std::strerror(errno);
            close(fd_);
            throw std::runtime_error("bind MAVLink UDP port " + std::to_string(port) + ": " + reason);
        }
    }
    ~MavlinkSocket() { close(fd_); }
    MavlinkSocket(const MavlinkSocket&) = delete;
    MavlinkSocket& operator=(const MavlinkSocket&) = delete;

    pollfd poll_entry() const { return {fd_, POLLIN, 0}; }

    // 把 socket 裡收得到的 datagram（最多 kMavlinkBatch 個）交給 link，回傳 link 要送給 server 的
    std::vector<dev_board::link::Datagram> receive(dev_board::link::BoardLink& board) {
        std::vector<dev_board::link::Datagram> to_server;
        for (int i = 0; i < kMavlinkBatch; ++i) {
            const ssize_t size = recv(fd_, buffer_.data(), buffer_.size(), 0);
            if (size < 0) {
                if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                    std::fprintf(stderr, "recv MAVLink: %s\n", std::strerror(errno));
                }
                break;
            }
            for (dev_board::link::Datagram& datagram :
                 board.on_mavlink(buffer_.data(), static_cast<std::size_t>(size), Clock::now())) {
                to_server.push_back(std::move(datagram));
            }
        }
        return to_server;
    }

private:
    int fd_ = -1;
    std::vector<std::uint8_t> buffer_;
};

void run(const dev_board::Config& config) {
    const std::uint32_t session_id = random_session_id();
    ServerSocket server(config.network);
    MavlinkSocket mavlink(config.network.mavlink_port);
    dev_board::DepthConnection depth(config);
    dev_board::link::BoardLink board(config, session_id);
    // 核心要求至少每 timing.interpolation_max_ms 時間前進一次（decision_core.h），設得比 50 ms 小時照它
    const Clock::duration tick_period =
        std::min<Clock::duration>(kTickPeriodMs, std::chrono::milliseconds(config.timing.interpolation_max_ms));
    std::printf("session_id %u, sending to server %s:%d, depth from %s:%d, MAVLink on UDP port %d\n", session_id,
                config.network.server_host.c_str(), config.network.server_port, config.network.depth_host.c_str(),
                config.network.depth_port, config.network.mavlink_port);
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
        // 同時等 TCP 深度、MAVLink 和下一次時間前進（M2 spec Q2 單執行緒 poll）
        pollfd ready[] = {depth.poll_entry(), mavlink.poll_entry()};
        const auto wait =
            std::chrono::ceil<std::chrono::milliseconds>(std::min(next_tick, depth.deadline()) - Clock::now());
        const int count = poll(ready, 2, static_cast<int>(std::max<std::chrono::milliseconds::rep>(wait.count(), 0)));
        if (count < 0 && errno != EINTR) {
            std::fprintf(stderr, "poll: %s\n", std::strerror(errno));
        }
        for (const dev_board::link::Datagram& datagram :
             depth.service(count > 0 ? ready[0].revents : 0, Clock::now(), board)) {
            server.send(datagram);
        }
        if (count > 0 && ready[1].revents != 0) {
            for (const dev_board::link::Datagram& datagram : mavlink.receive(board)) {
                server.send(datagram);
            }
        }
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
