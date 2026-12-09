#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <fstream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <mavlink/common/mavlink.h>

#include "core/config.h"
#include "core/decision_core.h"
#include "link/depth_tcp.h"
#include "link/recording.h"
#include "program/stop_signal.h"
#include "program/udp.h"
#include "synthetic/synthetic_depth.h"

// 回放程式：沒有 Gazebo 時代替橋接程式和 PX4，當 TCP server 送合成深度、用 UDP 送 MAVLink（M2 spec「模組」、§4）。
// 現在只有平地的場景（高度從命令列給）、30 FPS；場景、FPS、MAVLink 時間偏移在 M2 07 加。
// --play 播開發板錄的檔（M2 08）
namespace {

using Clock = std::chrono::steady_clock;
using Bytes = std::vector<std::uint8_t>;

// 相機 FPS（§4 約 30 FPS）
constexpr int kFramesPerSecond = 30;
// 平地離地高度的預設值：3 m（manual-tests 的 M2 一節）。命令列可以改，2.3、2.4 用 7.5 m（M2 05 使用者決定 O1）
constexpr double kDefaultHoverHeightM = 3.0;
// 播錄檔時等開發板連上、送完最後一幀，每次最多等這麼久就回頭看要不要結束
constexpr std::chrono::milliseconds kWaitForBoard{100};
// PX4 onboard 模式預設的頻率（§4、M2 spec Q8）
constexpr int kAttitudePerSecond = 100;
constexpr int kPositionPerSecond = 30;
// 跟 PX4 一樣用 autopilot 的 system、component id。開發板不看它們
constexpr std::uint8_t kPx4System = 1;
constexpr std::uint8_t kPx4Component = 1;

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

// 用 UDP 送 MAVLink 給開發板（代替 PX4 另開的 onboard instance，§4）：送到設定檔的 board_host、mavlink_port
class MavlinkSender {
public:
    explicit MavlinkSender(const dev_board::Config::Network& network)
        : destination_(network.board_host, network.mavlink_port, "MAVLink") {}

    // 水平停住：姿態 0、速度 0（manual-tests 的平地場景）
    void send_attitude(std::uint32_t time_boot_ms) {
        mavlink_message_t message{};
        mavlink_msg_attitude_pack(kPx4System, kPx4Component, &message, time_boot_ms, 0, 0, 0, 0, 0, 0);
        send(message);
    }

    // NED：down 是負的高度
    void send_position(std::uint32_t time_boot_ms, const dev_board::synthetic::Pose& pose) {
        mavlink_message_t message{};
        mavlink_msg_local_position_ned_pack(kPx4System, kPx4Component, &message, time_boot_ms,
                                            static_cast<float>(pose.north_m), static_cast<float>(pose.east_m),
                                            static_cast<float>(pose.down_m), 0, 0, 0);
        send(message);
    }

    // 播錄檔用：錄下來的 MAVLink datagram 原樣送
    void send_raw(const Bytes& datagram) { destination_.send(socket_, datagram.data(), datagram.size()); }

private:
    void send(const mavlink_message_t& message) {
        std::uint8_t bytes[MAVLINK_MAX_PACKET_LEN];
        const std::uint16_t size = mavlink_msg_to_send_buffer(bytes, &message);
        destination_.send(socket_, bytes, size);
    }

    dev_board::program::UdpSocket socket_;
    dev_board::program::UdpDestination destination_;
};

// 固定頻率的時間表：照排定的時間往後排，落後超過一個週期就從現在重排，不連續補
class Schedule {
public:
    Schedule(int per_second, Clock::time_point start)
        : period_(std::chrono::duration_cast<Clock::duration>(std::chrono::seconds(1)) / per_second), next_(start) {}

    Clock::time_point next() const { return next_; }

    // 到了排定的時間就回傳那個時間（用排定的時間，間隔跟真的來源一樣固定），並排下一次
    std::optional<Clock::time_point> due(Clock::time_point now) {
        if (now < next_) {
            return std::nullopt;
        }
        const Clock::time_point scheduled = next_;
        next_ += period_;
        if (next_ <= now) {
            next_ = now + period_;
        }
        return scheduled;
    }

private:
    Clock::duration period_;
    Clock::time_point next_;
};

void run(const dev_board::Config& config, double hover_height_m) {
    dev_board::synthetic::Pose pose;
    pose.down_m = -hover_height_m;
    const std::vector<std::uint16_t> depth_mm =
        dev_board::synthetic::synthesize_depth(dev_board::synthetic::Scene{}, config.camera, pose);
    const dev_board::Intrinsics& k = config.camera.depth;
    FrameServer server(config.network.depth_port);
    MavlinkSender mavlink(config.network);
    std::printf("listening on TCP port %d, flat ground %.1f m at %d FPS; MAVLink to %s:%d (ATTITUDE %d Hz, "
                "LOCAL_POSITION_NED %d Hz)\n",
                config.network.depth_port, hover_height_m, kFramesPerSecond, config.network.board_host.c_str(),
                config.network.mavlink_port, kAttitudePerSecond, kPositionPerSecond);
    std::fflush(stdout);

    // sim time 從啟動算起（毫秒）：深度幀的 timestamp 和 MAVLink 的 time_boot_ms 同一個零點（§4、M2 spec「模組」）
    const Clock::time_point start = Clock::now();
    const auto sim_time_ms = [start](Clock::time_point at) {
        return std::chrono::duration_cast<std::chrono::milliseconds>(at - start).count();
    };
    Schedule frames(kFramesPerSecond, start);
    Schedule attitudes(kAttitudePerSecond, start);
    Schedule positions(kPositionPerSecond, start);
    std::uint32_t frame_id = 0;
    while (!dev_board::program::stop_requested()) {
        const Clock::time_point now = Clock::now();
        if (const std::optional<Clock::time_point> at = frames.due(now)) {
            server.offer(dev_board::link::encode_depth_frame(dev_board::DepthFrame{
                frame_id++, static_cast<std::uint64_t>(sim_time_ms(*at)), k.width, k.height, depth_mm}));
        }
        if (const std::optional<Clock::time_point> at = attitudes.due(now)) {
            mavlink.send_attitude(static_cast<std::uint32_t>(sim_time_ms(*at)));
        }
        if (const std::optional<Clock::time_point> at = positions.due(now)) {
            mavlink.send_position(static_cast<std::uint32_t>(sim_time_ms(*at)), pose);
        }
        server.serve(std::min({frames.next(), attitudes.next(), positions.next()}));
    }
}

// 錄檔裡的 TCP 位元組切成一幀一幀（§4：20 bytes 表頭＋payload）。錄的是開發板一次 recv 收到的，
// 一次可能是半幀、也可能好幾幀；播的時候要一幀一幀送，新連線才一定從表頭開始。
// 表頭的 payload_size 跟設定檔的尺寸對不上就是錄的當時也錯亂的資料（開發板會斷線重連）：之後的位元組丟掉，
// 等錄檔裡的重連（reset）
class FrameCutter {
public:
    explicit FrameCutter(const dev_board::Intrinsics& depth)
        : payload_bytes_(static_cast<std::size_t>(dev_board::link::depth_payload_bytes(depth.width, depth.height))) {}

    std::vector<Bytes> feed(const Bytes& chunk) {
        std::vector<Bytes> frames;
        if (corrupt_) {
            return frames;
        }
        buffer_.insert(buffer_.end(), chunk.begin(), chunk.end());
        const std::size_t frame_bytes = dev_board::link::kDepthHeaderBytes + payload_bytes_;
        while (buffer_.size() >= dev_board::link::kDepthHeaderBytes) {
            const std::uint64_t payload_size = dev_board::link::read_depth_header(buffer_.data()).payload_size;
            if (payload_size != payload_bytes_) {
                corrupt_ = true;
                std::printf("recording: corrupt frame header (payload_size %llu, expected %zu), skipping until the recorded reconnect\n",
                            static_cast<unsigned long long>(payload_size), payload_bytes_);
                std::fflush(stdout);
                buffer_.clear();
                break;
            }
            if (buffer_.size() < frame_bytes) {
                break;
            }
            frames.emplace_back(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(frame_bytes));
            buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(frame_bytes));
        }
        return frames;
    }

    // 錄檔裡的斷線、重連：從下一個表頭開始
    void reset() {
        buffer_.clear();
        corrupt_ = false;
    }

private:
    std::size_t payload_bytes_;
    Bytes buffer_;
    bool corrupt_ = false;
};

// 錄檔裡一個輸入送出去（M2 spec Q4）：TCP 位元組切成幀排進去，MAVLink 原樣送，斷線、重連重新切，
// server 的 datagram 和時間前進不送（按鈕由假 server 重按）。回傳這個輸入送出的 MAVLink datagram 數
std::size_t play_input(const dev_board::link::RecordedInput& input, FrameCutter& cutter, FrameServer& server,
                       MavlinkSender& mavlink) {
    switch (input.kind) {
        case dev_board::link::InputKind::tcp_bytes:
            for (Bytes& frame : cutter.feed(input.bytes)) {
                server.enqueue(std::move(frame));
            }
            return 0;
        case dev_board::link::InputKind::mavlink:
            mavlink.send_raw(input.bytes);
            return 1;
        case dev_board::link::InputKind::tcp_connected:
        case dev_board::link::InputKind::tcp_disconnected:
            cutter.reset();
            return 0;
        case dev_board::link::InputKind::server_datagram:
        case dev_board::link::InputKind::tick:
            return 0;
    }
    return 0;
}

// 等到有開發板連上（或被 Ctrl-C 中斷）
void wait_for_board(FrameServer& server) {
    while (!dev_board::program::stop_requested() && !server.has_client()) {
        server.serve(Clock::now() + kWaitForBoard);
    }
}

// 播錄檔（M2 spec Q4、「模組」）：等開發板連上，然後照錄檔裡的相對時間送 TCP 位元組（一幀一幀）和 MAVLink。
// 播完印一行就結束
void play_recording(const dev_board::Config& config, const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        throw std::runtime_error("cannot read " + path);
    }
    dev_board::link::RecordingReader reader(file);
    reader.require_depth_size(config.camera.depth.width, config.camera.depth.height);
    FrameServer server(config.network.depth_port);
    MavlinkSender mavlink(config.network);
    FrameCutter cutter(config.camera.depth);
    std::printf("listening on TCP port %d, waiting for the board to play %s; MAVLink to %s:%d\n",
                config.network.depth_port, path.c_str(), config.network.board_host.c_str(), config.network.mavlink_port);
    std::fflush(stdout);
    wait_for_board(server);

    std::optional<dev_board::link::RecordedInput> next = reader.next();
    if (!next) {
        std::printf("recording is empty\n");
        return;
    }
    // 第一個輸入的本機時間對應連上的這一刻：之後每個輸入照錄的當時的間隔送
    const dev_board::Now origin = next->now;
    const Clock::time_point start = Clock::now();
    std::size_t mavlink_sent = 0;
    while (!dev_board::program::stop_requested() && next) {
        const Clock::time_point due = start + (next->now - origin);
        if (Clock::now() < due) {
            server.serve(due);
            continue;
        }
        mavlink_sent += play_input(*next, cutter, server, mavlink);
        next = reader.next();
    }
    // 排著的幀送完才結束，最後一幀不會被關掉的連線吃掉
    while (!dev_board::program::stop_requested() && !server.drained()) {
        server.serve(Clock::now() + kWaitForBoard);
    }
    // Ctrl-C 中斷時不是播完：讓人看得出來
    std::printf("recording %s: %zu frames, %zu MAVLink datagrams\n",
                dev_board::program::stop_requested() ? "stopped" : "finished", server.frames_enqueued(), mavlink_sent);
    if (reader.truncated()) {
        std::printf("warning: the last input in %s is incomplete (recording was cut off)\n", path.c_str());
    }
    std::fflush(stdout);
}

// 命令列的高度：正的有限數字，整串都要是數字。不是的話回空的
std::optional<double> parse_height(const char* text) {
    char* end = nullptr;
    const double value = std::strtod(text, &end);
    if (end == text || *end != '\0' || !std::isfinite(value) || value <= 0) {
        return std::nullopt;
    }
    return value;
}

}  // namespace

int main(int argc, char** argv) {
    const bool play = argc == 4 && std::strcmp(argv[2], "--play") == 0;
    const std::optional<double> height_m = argc == 3 ? parse_height(argv[2]) : std::optional<double>(kDefaultHoverHeightM);
    if (!play && ((argc != 2 && argc != 3) || !height_m)) {
        std::fprintf(stderr,
                     "usage: %s <config.json> [flat ground height in metres, default %.1f]\n"
                     "       %s <config.json> --play <recording file>\n",
                     argv[0], kDefaultHoverHeightM, argv[0]);
        return 2;
    }
    dev_board::program::handle_stop_signals();
    try {
        if (play) {
            play_recording(dev_board::load_config(argv[1]), argv[3]);
            return 0;
        }
        run(dev_board::load_config(argv[1]), *height_m);
    } catch (const dev_board::ConfigError& error) {
        std::fprintf(stderr, "config error: %s\n", error.what());
        return 1;
    } catch (const std::runtime_error& error) {
        std::fprintf(stderr, "error: %s\n", error.what());
        return 1;
    }
    return 0;
}
