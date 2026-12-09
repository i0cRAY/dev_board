#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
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
#include "synthetic/scenes.h"
#include "synthetic/synthetic_depth.h"

// 回放程式：沒有 Gazebo 時代替橋接程式和 PX4，當 TCP server 送合成深度、用 UDP 送 MAVLink（M2 spec「模組」、§4）。
// --scene 選 src/synthetic/scenes.h 的具名場景，--fps 調深度的 FPS，--mavlink-offset-ms 讓 MAVLink 的時間跟深度幀差一個
// 偏移；執行中按 d、m 停掉／恢復深度、MAVLink（M2 07）。--play 播開發板錄的檔（M2 08）
namespace {

using Clock = std::chrono::steady_clock;
using Bytes = std::vector<std::uint8_t>;

// 相機 FPS 的預設值（§4 約 30 FPS）；命令列可以改（manual-tests 2.11 用 5）
constexpr int kDefaultFramesPerSecond = 30;
// 命令列 FPS 的上限：再高沒有意義，也避免時間表的週期變 0
constexpr int kMaxFramesPerSecond = 1000;
// 預設場景：平地離地 3 m（manual-tests 的 M2 一節）
constexpr const char* kDefaultScene = "flat-3m";
// MAVLink 時間偏移的上限（毫秒）：time_boot_ms 是 32 位元，偏移太大會繞回去
constexpr std::int64_t kMaxMavlinkOffsetMs = 1'000'000'000;
// 執行中的按鍵（M2 07）：切換停掉／恢復
constexpr char kDepthKey = 'd';
constexpr char kMavlinkKey = 'm';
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

// 從終端機（或管線）收執行中的按鍵。stdin 是終端機時切成逐字元模式，按鍵不用 Enter；結束時還原。
// 背景執行時（行程群組不是終端機的前景）讀 stdin 或改終端機設定都會被 SIGTTIN／SIGTTOU 停掉，所以那時不讀、不改；
// 之後被 fg 拉到前景才開始收
class KeyInput {
public:
    KeyInput() : on_terminal_(isatty(STDIN_FILENO) != 0) {}
    ~KeyInput() {
        if (restore_ && still_ours()) {
            // 前景啟動、Ctrl-Z、bg 之後收到結束訊號時，這時在背景：tcsetattr 會收到 SIGTTOU 被停住，程式結束不了。
            // 暫時忽略 SIGTTOU 才還原得了終端機
            struct sigaction ignore {};
            ignore.sa_handler = SIG_IGN;
            sigemptyset(&ignore.sa_mask);
            struct sigaction previous {};
            sigaction(SIGTTOU, &ignore, &previous);
            tcsetattr(STDIN_FILENO, TCSANOW, &saved_);
            sigaction(SIGTTOU, &previous, nullptr);
        }
    }
    KeyInput(const KeyInput&) = delete;
    KeyInput& operator=(const KeyInput&) = delete;

    // 這一刻已經按下、還沒讀的鍵，不等。stdin 關了（EOF、管線的另一端關掉）之後都回空的
    std::string pending() {
        std::string keys;
        if (closed_ || (on_terminal_ && !in_foreground())) {
            return keys;
        }
        ensure_raw_mode();
        pollfd fd = {STDIN_FILENO, POLLIN, 0};
        if (poll(&fd, 1, 0) <= 0) {
            return keys;
        }
        char buffer[64];
        const ssize_t got = (fd.revents & POLLIN) ? read(STDIN_FILENO, buffer, sizeof(buffer)) : 0;
        if (got > 0) {
            keys.assign(buffer, static_cast<std::size_t>(got));
        } else if (got == 0 || (errno != EAGAIN && errno != EINTR)) {
            closed_ = true;
        }
        return keys;
    }

private:
    static bool in_foreground() { return tcgetpgrp(STDIN_FILENO) == getpgrp(); }

    // 逐字元模式：沒有行編輯（ICANON）也不回顯（ECHO）
    static bool is_raw(const termios& modes) { return (modes.c_lflag & (ICANON | ECHO)) == 0; }

    // 終端機還是我們剛才設的模式才還原：Ctrl-Z 之後 shell 已經換回它自己的設定，shell 的提示列（例如 readline）
    // 也是 ICANON、ECHO 都關，只看這兩個旗標會把它當成我們的，寫回開始時存的設定就蓋掉了 shell 的。
    // 所以整組輸入、輸出、本地旗標都要跟我們設的一樣
    bool still_ours() const {
        termios now{};
        return tcgetattr(STDIN_FILENO, &now) == 0 && now.c_iflag == raw_.c_iflag && now.c_oflag == raw_.c_oflag &&
               now.c_lflag == raw_.c_lflag;
    }

    // 在前景時確認終端機是逐字元模式。每次都看，因為 Ctrl-Z 之後 shell 會換回它自己的設定，fg 回來要再設一次
    void ensure_raw_mode() {
        if (!on_terminal_) {
            return;
        }
        termios now{};
        if (tcgetattr(STDIN_FILENO, &now) != 0 || is_raw(now)) {
            return;
        }
        saved_ = now;  // 結束時還原成進入逐字元模式之前的樣子
        raw_ = now;
        raw_.c_lflag &= ~static_cast<tcflag_t>(ICANON | ECHO);
        restore_ = tcsetattr(STDIN_FILENO, TCSANOW, &raw_) == 0;
    }

    bool on_terminal_;
    termios saved_{};  // 進入逐字元模式之前的設定
    termios raw_{};    // 我們設的逐字元模式
    bool restore_ = false;
    bool closed_ = false;
};

// 深度和 MAVLink 各自能停掉、恢復（manual-tests 2.6～2.9）：停掉時照排定的時間往前走，只是不送，
// 恢復後的深度幀 sim time 和 MAVLink 的 time_boot_ms 照樣是現在的時間，接收端看到的就是一段空白
struct Switches {
    bool depth_on = true;
    bool mavlink_on = true;

    void press(char key) {
        if (key == kDepthKey) {
            depth_on = !depth_on;
            std::printf("depth %s\n", depth_on ? "resumed" : "stopped");
        } else if (key == kMavlinkKey) {
            mavlink_on = !mavlink_on;
            std::printf("MAVLink %s\n", mavlink_on ? "resumed" : "stopped");
        } else {
            return;
        }
        std::fflush(stdout);
    }
};

// 命令列：沒給的用預設值
struct LiveOptions {
    std::string scene = kDefaultScene;
    int frames_per_second = kDefaultFramesPerSecond;
    std::int64_t mavlink_offset_ms = 0;
};

void run(const dev_board::Config& config, const LiveOptions& options) {
    const std::optional<dev_board::synthetic::NamedScene> scene =
        dev_board::synthetic::find_scene(options.scene, config.camera);
    if (!scene) {
        throw std::runtime_error("unknown scene " + options.scene);
    }
    const std::vector<std::vector<std::uint16_t>> depths = dev_board::synthetic::synthesize_variants(*scene, config.camera);
    const dev_board::Intrinsics& k = config.camera.depth;
    FrameServer server(config.network.depth_port);
    MavlinkSender mavlink(config.network);
    std::printf("listening on TCP port %d, scene %s at %d FPS; MAVLink to %s:%d (ATTITUDE %d Hz, LOCAL_POSITION_NED "
                "%d Hz, time offset %+lld ms)\nkeys: %c stops or resumes depth, %c stops or resumes MAVLink\n",
                config.network.depth_port, options.scene.c_str(), options.frames_per_second,
                config.network.board_host.c_str(), config.network.mavlink_port, kAttitudePerSecond, kPositionPerSecond,
                static_cast<long long>(options.mavlink_offset_ms), kDepthKey, kMavlinkKey);
    std::fflush(stdout);

    // sim time 從啟動算起（毫秒）：深度幀的 timestamp 和 MAVLink 的 time_boot_ms 同一個零點（§4、M2 spec「模組」），
    // MAVLink 再加命令列的偏移（manual-tests 2.9）
    const Clock::time_point start = Clock::now();
    const auto sim_time_ms = [start](Clock::time_point at) {
        return std::chrono::duration_cast<std::chrono::milliseconds>(at - start).count();
    };
    Schedule frames(options.frames_per_second, start);
    Schedule attitudes(kAttitudePerSecond, start);
    Schedule positions(kPositionPerSecond, start);
    KeyInput keys;
    Switches switches;
    std::uint32_t frame_id = 0;
    while (!dev_board::program::stop_requested()) {
        for (const char key : keys.pending()) {
            switches.press(key);
        }
        const Clock::time_point now = Clock::now();
        if (const std::optional<Clock::time_point> at = frames.due(now); at && switches.depth_on) {
            const std::vector<std::uint16_t>& depth = depths[scene->cycle[frame_id % scene->cycle.size()]];
            server.offer(dev_board::link::encode_depth_frame(
                dev_board::DepthFrame{frame_id, static_cast<std::uint64_t>(sim_time_ms(*at)), k.width, k.height, depth}));
            ++frame_id;
        }
        // time_boot_ms 是無號的：負偏移的前幾秒沒有對得上的時間，不送
        const auto mavlink_time_ms = [&](Clock::time_point at) { return sim_time_ms(at) + options.mavlink_offset_ms; };
        if (const std::optional<Clock::time_point> at = attitudes.due(now); at && switches.mavlink_on && mavlink_time_ms(*at) >= 0) {
            mavlink.send_attitude(static_cast<std::uint32_t>(mavlink_time_ms(*at)));
        }
        if (const std::optional<Clock::time_point> at = positions.due(now); at && switches.mavlink_on && mavlink_time_ms(*at) >= 0) {
            mavlink.send_position(static_cast<std::uint32_t>(mavlink_time_ms(*at)), scene->pose);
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

// 命令列的整數：整串都要是數字，在 [low, high] 裡。不是的話回空的
std::optional<std::int64_t> parse_integer(const char* text, std::int64_t low, std::int64_t high) {
    char* end = nullptr;
    errno = 0;
    const long long value = std::strtoll(text, &end, 10);
    if (end == text || *end != '\0' || errno == ERANGE || value < low || value > high) {
        return std::nullopt;
    }
    return value;
}

struct Arguments {
    LiveOptions live;
    std::optional<std::string> play;  // --play 的錄檔
};

// 解析 argv[2] 以後的選項，場景要是 scene_names() 裡的。--play 不能跟 --scene、--fps、--mavlink-offset-ms 一起用
// （播錄檔不用它們）。錯的印出哪個選項錯在哪裡，回空的
std::optional<Arguments> parse_arguments(int argc, char** argv) {
    const auto reject = [](const std::string& option, const std::string& problem) {
        std::fprintf(stderr, "%s: %s\n", option.c_str(), problem.c_str());
        return std::nullopt;
    };
    Arguments arguments;
    bool live_option_given = false;
    for (int i = 2; i < argc; i += 2) {
        const std::string option = argv[i];
        if (option.rfind("--", 0) != 0) {
            // 例如 M2 05 的位置參數（平地高度），已經換成 --scene
            return reject("argument", "'" + option + "' is not an option (options start with --)");
        }
        if (i + 1 >= argc) {
            return reject(option, "needs a value");
        }
        const std::string value = argv[i + 1];
        if (option == "--play") {
            arguments.play = value;
            continue;
        }
        live_option_given = true;
        if (option == "--scene") {
            const std::vector<std::string>& names = dev_board::synthetic::scene_names();
            if (std::find(names.begin(), names.end(), value) == names.end()) {
                return reject(option, "unknown scene '" + value + "'");
            }
            arguments.live.scene = value;
        } else if (option == "--fps") {
            const std::optional<std::int64_t> fps = parse_integer(value.c_str(), 1, kMaxFramesPerSecond);
            if (!fps) {
                return reject(option, "expected an integer 1-" + std::to_string(kMaxFramesPerSecond) + ", got '" + value + "'");
            }
            arguments.live.frames_per_second = static_cast<int>(*fps);
        } else if (option == "--mavlink-offset-ms") {
            const std::optional<std::int64_t> offset = parse_integer(value.c_str(), -kMaxMavlinkOffsetMs, kMaxMavlinkOffsetMs);
            if (!offset) {
                return reject(option, "expected an integer within +-" + std::to_string(kMaxMavlinkOffsetMs) + ", got '" + value + "'");
            }
            arguments.live.mavlink_offset_ms = *offset;
        } else {
            return reject(option, "unknown option");
        }
    }
    if (arguments.play && live_option_given) {
        return reject("--play", "cannot be combined with --scene, --fps or --mavlink-offset-ms");
    }
    return arguments;
}

void print_usage(const char* program) {
    std::string scenes;
    for (const std::string& name : dev_board::synthetic::scene_names()) {
        scenes += (scenes.empty() ? "" : ", ") + name;
    }
    std::fprintf(stderr,
                 "usage: %s <config.json> [--scene <name>] [--fps <1-%d>] [--mavlink-offset-ms <milliseconds>]\n"
                 "       %s <config.json> --play <recording file>\n"
                 "scenes (default %s): %s\n"
                 "keys while running: %c stops or resumes depth, %c stops or resumes MAVLink\n",
                 program, kMaxFramesPerSecond, program, kDefaultScene, scenes.c_str(), kDepthKey, kMavlinkKey);
}

}  // namespace

int main(int argc, char** argv) {
    const std::optional<Arguments> arguments = argc >= 2 ? parse_arguments(argc, argv) : std::nullopt;
    if (!arguments) {
        print_usage(argv[0]);
        return 2;
    }
    dev_board::program::handle_stop_signals();
    try {
        const dev_board::Config config = dev_board::load_config(argv[1]);
        if (arguments->play) {
            play_recording(config, *arguments->play);
        } else {
            run(config, arguments->live);
        }
    } catch (const dev_board::ConfigError& error) {
        std::fprintf(stderr, "config error: %s\n", error.what());
        return 1;
    } catch (const std::runtime_error& error) {
        std::fprintf(stderr, "error: %s\n", error.what());
        return 1;
    }
    return 0;
}
