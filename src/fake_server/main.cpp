#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <optional>
#include <stdexcept>
#include <string>
#include <variant>

#include "core/config.h"
#include "core/decision_core.h"
#include "link/server_link.h"
#include "program/stop_signal.h"

// 假 server：收開發板送來的訊息，解碼後印一行並寫檔（M2 spec Q7）。通訊的邏輯在 server 端 link
namespace {

using Clock = std::chrono::steady_clock;

// 等收資料時最多等多久就回頭看要不要結束：Ctrl-C 剛好落在處理訊息的空檔時，也不會卡在收資料上
constexpr int kStopCheckPeriodMs = 200;

// 一個 datagram 最多 1200 bytes（§9.1），收的緩衝留大一點，太長的照樣收進來再由解碼擋掉
constexpr std::size_t kReceiveBufferBytes = 2048;

// 收開發板訊息的 UDP socket，綁設定檔的 server_port（開發板 → server）
class BoardSocket {
public:
    explicit BoardSocket(int port) {
        fd_ = socket(AF_INET, SOCK_DGRAM, 0);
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
            throw std::runtime_error("bind UDP port " + std::to_string(port) + ": " + reason);
        }
    }
    ~BoardSocket() { close(fd_); }
    BoardSocket(const BoardSocket&) = delete;
    BoardSocket& operator=(const BoardSocket&) = delete;

    // 收一個 datagram；kStopCheckPeriodMs 內沒有資料、或被訊號中斷時回空的
    std::optional<dev_board::link::Datagram> receive() const {
        pollfd ready{fd_, POLLIN, 0};
        const int count = poll(&ready, 1, kStopCheckPeriodMs);
        if (count <= 0) {
            if (count < 0 && errno != EINTR) {
                std::fprintf(stderr, "poll: %s\n", std::strerror(errno));
            }
            return std::nullopt;
        }
        dev_board::link::Datagram buffer(kReceiveBufferBytes);
        const ssize_t size = recv(fd_, buffer.data(), buffer.size(), 0);
        if (size < 0) {
            if (errno != EINTR) {
                std::fprintf(stderr, "recv: %s\n", std::strerror(errno));
            }
            return std::nullopt;
        }
        buffer.resize(static_cast<std::size_t>(size));
        return buffer;
    }

private:
    int fd_ = -1;
};

std::string timestamp_text(const std::optional<std::uint64_t>& timestamp_ms) {
    return timestamp_ms ? std::to_string(*timestamp_ms) : "null";
}

// agl 印到公釐；沒有值印 null（§9.3 的寫法）
std::string agl_text(const std::optional<double>& agl) {
    if (!agl) {
        return "null";
    }
    char text[32];
    std::snprintf(text, sizeof(text), "%.3f", *agl);
    return text;
}

// 每種 payload 印成「type 欄位=值…」，enum 用 spec 的字串（核心的 to_string，G-3）
struct DescribePayload {
    std::string operator()(const dev_board::link::Height& height) const {
        return "height agl=" + agl_text(height.agl);
    }
    std::string operator()(const dev_board::link::Heartbeat& heartbeat) const {
        return "heartbeat state=" + std::string(dev_board::to_string(heartbeat.state)) +
               " fps=" + std::to_string(heartbeat.fps);
    }
};

// 一則訊息印成一行，不含收到的時間：同一串訊息每次寫出來的檔案都一樣（M2 spec user story 14）
std::string describe(const dev_board::link::BoardMessage& message) {
    return std::visit(DescribePayload{}, message.payload) +
           " session_id=" + std::to_string(message.envelope.session_id) +
           " seq=" + std::to_string(message.envelope.seq) +
           " timestamp=" + timestamp_text(message.envelope.timestamp_ms);
}

void run(const dev_board::Config& config, const std::string& log_path) {
    // 先綁 port 再開檔：已經有假 server 在跑時，綁不到就結束，不會清掉它正在寫的檔案
    const BoardSocket socket(config.network.server_port);
    std::ofstream log(log_path);
    if (!log) {
        throw std::runtime_error("cannot write " + log_path);
    }
    dev_board::link::ServerLink server;
    std::printf("listening on UDP port %d, writing %s\n", config.network.server_port, log_path.c_str());
    std::fflush(stdout);

    const Clock::time_point start = Clock::now();
    while (!dev_board::program::stop_requested()) {
        const std::optional<dev_board::link::Datagram> datagram = socket.receive();
        if (!datagram) {
            continue;
        }
        const std::optional<dev_board::link::BoardMessage> message = server.on_datagram(*datagram);
        if (!message) {
            std::fprintf(stderr, "undecodable datagram: %zu bytes\n", datagram->size());
            continue;
        }
        const std::string line = describe(*message);
        // 螢幕上加收到的時間（啟動後幾秒），看頻率用；檔案不加
        const double elapsed_s = std::chrono::duration<double>(Clock::now() - start).count();
        std::printf("[%8.3f s] %s\n", elapsed_s, line.c_str());
        std::fflush(stdout);
        log << line << '\n' << std::flush;
        if (!log) {
            // 檔案是拿來逐筆比對的（M2 spec user story 14），少寫了就不能當紀錄用：停下來報錯
            throw std::runtime_error("cannot write " + log_path);
        }
    }
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 3) {
        std::fprintf(stderr, "usage: %s <config.json> <log file>\n", argv[0]);
        return 2;
    }
    dev_board::program::handle_stop_signals();
    try {
        run(dev_board::load_config(argv[1]), argv[2]);
    } catch (const dev_board::ConfigError& error) {
        std::fprintf(stderr, "config error: %s\n", error.what());
        return 1;
    } catch (const std::runtime_error& error) {
        std::fprintf(stderr, "error: %s\n", error.what());
        return 1;
    }
    return 0;
}
