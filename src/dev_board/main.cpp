#include <poll.h>
#include <sys/socket.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "core/config.h"
#include "dev_board/depth_connection.h"
#include "link/board_link.h"
#include "link/describe.h"
#include "link/offline_replay.h"
#include "link/recording.h"
#include "program/session_id.h"
#include "program/stop_signal.h"
#include "program/udp.h"

// 開發板程式：讀設定檔、開 socket、單執行緒 poll 迴圈（M2 spec Q2）。通訊的邏輯都在 link，這裡只搬位元組。
// MAVLink 只收不送（§4）
namespace {

using Clock = std::chrono::steady_clock;

// M2 spec「模組」：每 50 ms 時間前進一次
constexpr std::chrono::milliseconds kTickPeriodMs{50};

// 一個 datagram 最多 MAVLink 2 的一則 280 bytes，PX4 會把幾則湊成一個 UDP 封包：收的緩衝留到 UDP 的上限，
// 不會把湊起來的封包截斷。server 的訊息 < 1200 bytes（§9.1），用同樣大小的緩衝，太長的照樣收進來由解碼擋掉
constexpr std::size_t kReceiveBufferBytes = 65536;
// 一次醒來最多收幾個 datagram：送得很快時也輪得到時間前進和深度（PX4 每秒約 130 則）
constexpr int kReceiveBatch = 64;

// 收 UDP 的 socket：PX4 的 MAVLink（mavlink_port，只收不送，§4、M2 spec Q8）、server 的請求和 ack（command_port，§9.1）
class UdpReceiver {
public:
    UdpReceiver(int port, const std::string& name)
        : socket_(port, name), name_(name), buffer_(kReceiveBufferBytes) {}

    pollfd poll_entry() const { return {socket_.fd(), POLLIN, 0}; }

    // 把 socket 裡收得到的 datagram（最多 kReceiveBatch 個）交給 link（board 的 on_mavlink 或 on_server_datagram），
    // 回傳 link 要送給 server 的
    using Handler = std::vector<dev_board::link::Datagram> (dev_board::link::BoardLink::*)(const std::uint8_t*,
                                                                                            std::size_t, Clock::time_point);
    std::vector<dev_board::link::Datagram> receive(dev_board::link::BoardLink& board, Handler handler) {
        std::vector<dev_board::link::Datagram> to_server;
        for (int i = 0; i < kReceiveBatch; ++i) {
            const ssize_t size = recv(socket_.fd(), buffer_.data(), buffer_.size(), 0);
            if (size < 0) {
                if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                    std::fprintf(stderr, "recv %s: %s\n", name_.c_str(), std::strerror(errno));
                }
                break;
            }
            for (dev_board::link::Datagram& datagram :
                 (board.*handler)(buffer_.data(), static_cast<std::size_t>(size), Clock::now())) {
                to_server.push_back(std::move(datagram));
            }
        }
        return to_server;
    }

private:
    dev_board::program::UdpSocket socket_;
    std::string name_;
    std::vector<std::uint8_t> buffer_;
};

// 錄檔打開時：交給 link 的每個輸入都寫進檔案（M2 spec Q3）。先開 socket 再開檔，綁不到 port 時不會清掉舊的錄檔
class Recorder {
public:
    Recorder(const std::string& path, std::uint32_t session_id, const dev_board::Intrinsics& depth)
        : file_(open(path)), writer_(file_, session_id, depth.width, depth.height) {}
    dev_board::link::RecordingWriter& writer() { return writer_; }

private:
    // 開不了要在寫檔頭之前報，訊息才有檔名。已經有這個檔就不開（M2 08 review A1 使用者決定）：
    // 錄檔是追問題的唯一證據，不能重打一次指令就蓋掉
    static std::ofstream open(const std::string& path) {
        if (std::filesystem::is_regular_file(path)) {
            throw std::runtime_error("refusing to overwrite " + path + " (delete it first to record again)");
        }
        std::ofstream file(path, std::ios::binary);
        if (!file) {
            throw std::runtime_error("cannot write " + path);
        }
        return file;
    }

    std::ofstream file_;
    dev_board::link::RecordingWriter writer_;
};

void run(const dev_board::Config& config, const std::optional<std::string>& record_path) {
    const std::uint32_t session_id = dev_board::program::random_session_id();
    // 送給 server（§9.1）
    const dev_board::program::UdpSocket server_socket;
    dev_board::program::UdpDestination server(config.network.server_host, config.network.server_port, "server");
    UdpReceiver mavlink(config.network.mavlink_port, "MAVLink");
    UdpReceiver commands(config.network.command_port, "command");
    dev_board::DepthConnection depth(config);
    dev_board::link::BoardLink board(config, session_id);
    std::optional<Recorder> recorder;
    if (record_path) {
        recorder.emplace(*record_path, session_id, config.camera.depth);
        board.record_to(recorder->writer());
        std::printf("recording to %s\n", record_path->c_str());
    }
    // 核心要求至少每 timing.interpolation_max_ms 時間前進一次（decision_core.h），設得比 50 ms 小時照它
    const Clock::duration tick_period =
        std::min<Clock::duration>(kTickPeriodMs, std::chrono::milliseconds(config.timing.interpolation_max_ms));
    std::printf("session_id %u, sending to server %s:%d, requests on UDP port %d, depth from %s:%d, "
                "MAVLink on UDP port %d\n",
                session_id, config.network.server_host.c_str(), config.network.server_port,
                config.network.command_port, config.network.depth_host.c_str(), config.network.depth_port,
                config.network.mavlink_port);
    std::fflush(stdout);

    Clock::time_point next_tick = Clock::now();
    while (!dev_board::program::stop_requested()) {
        const Clock::time_point now = Clock::now();
        if (now >= next_tick) {
            for (const dev_board::link::Datagram& datagram : board.on_tick(now)) {
                server.send(server_socket, datagram.data(), datagram.size());
            }
            // 照原本的時間表排；落後超過一個週期就從現在重排，不連續補
            next_tick += tick_period;
            if (next_tick <= now) {
                next_tick = now + tick_period;
            }
        }
        // 同時等 TCP 深度、MAVLink、server 的請求和下一次時間前進（M2 spec Q2 單執行緒 poll）
        pollfd ready[] = {depth.poll_entry(), mavlink.poll_entry(), commands.poll_entry()};
        const auto wait =
            std::chrono::ceil<std::chrono::milliseconds>(std::min(next_tick, depth.deadline()) - Clock::now());
        const int count = poll(ready, std::size(ready), static_cast<int>(std::max<std::chrono::milliseconds::rep>(wait.count(), 0)));
        if (count < 0 && errno != EINTR) {
            std::fprintf(stderr, "poll: %s\n", std::strerror(errno));
        }
        for (const dev_board::link::Datagram& datagram :
             depth.service(count > 0 ? ready[0].revents : 0, Clock::now(), board)) {
            server.send(server_socket, datagram.data(), datagram.size());
        }
        if (count > 0 && ready[1].revents != 0) {
            for (const dev_board::link::Datagram& datagram :
                 mavlink.receive(board, &dev_board::link::BoardLink::on_mavlink)) {
                server.send(server_socket, datagram.data(), datagram.size());
            }
        }
        if (count > 0 && ready[2].revents != 0) {
            for (const dev_board::link::Datagram& datagram :
                 commands.receive(board, &dev_board::link::BoardLink::on_server_datagram)) {
                server.send(server_socket, datagram.data(), datagram.size());
            }
        }
    }
}

// 離線回放（M2 spec Q10）：不開 socket，讀錄檔、把開發板端 link 要送的 datagram 解碼後一行一行印出來，
// 格式跟假 server 的檔案一樣（逐行可以比對）
void replay_offline(const dev_board::Config& config, const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        throw std::runtime_error("cannot read " + path);
    }
    const dev_board::link::OfflineReplay replayed = dev_board::link::replay_offline(file, config);
    for (const dev_board::link::Datagram& datagram : replayed.sent) {
        std::printf("%s\n", dev_board::link::describe(datagram).c_str());
    }
    if (replayed.truncated) {
        std::fprintf(stderr, "warning: the last input in %s is incomplete (recording was cut off)\n", path.c_str());
    }
}

constexpr const char* kUsage =
    "usage: %s <config.json> [--record <file>]\n"
    "       %s <config.json> --replay-offline <file>\n";

}  // namespace

int main(int argc, char** argv) {
    // 錄檔要自己加 --record 才開，沒有擋 H1V1：H1V1 的 rootfs 是 ramdisk，不要在板子上加（M2 spec Q3）
    std::optional<std::string> record_path;
    std::optional<std::string> offline_path;
    if (argc == 4 && std::strcmp(argv[2], "--record") == 0) {
        record_path = argv[3];
    } else if (argc == 4 && std::strcmp(argv[2], "--replay-offline") == 0) {
        offline_path = argv[3];
    } else if (argc != 2) {
        std::fprintf(stderr, kUsage, argv[0], argv[0]);
        return 2;
    }
    dev_board::program::handle_stop_signals();
    try {
        if (offline_path) {
            replay_offline(dev_board::load_config(argv[1]), *offline_path);
            return 0;
        }
        run(dev_board::load_config(argv[1]), record_path);
    } catch (const dev_board::ConfigError& error) {
        std::fprintf(stderr, "config error: %s\n", error.what());
        return 1;
    } catch (const std::runtime_error& error) {
        std::fprintf(stderr, "error: %s\n", error.what());
        return 1;
    }
    return 0;
}
