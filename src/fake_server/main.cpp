#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "core/config.h"
#include "core/decision_core.h"
#include "link/messages.h"
#include "link/server_link.h"
#include "program/session_id.h"
#include "program/stop_signal.h"
#include "program/udp.h"

// 假 server：從 stdin 讀指令送推薦、換一個、確認；收開發板送來的訊息，解碼後印一行並寫檔（M2 spec Q7）。
// height 在螢幕上每秒只印一行摘要，檔案照樣每則一行（M2 04 使用者決定 O1）。通訊的邏輯在 server 端 link。
// 印出和寫檔的只有收到的訊息；送出的請求和重送只印在螢幕上，server 回的 ack 不印。
// drop、delay、restart 用來驗掉包、晚到、重啟（M2 06）：依 §9.1 丟掉的訊息（結果不是正在等的、seq 比上一則舊）
// 只印在螢幕上，不寫檔
namespace {

using Clock = std::chrono::steady_clock;

// 等指令或資料時最多等多久就回頭看要不要結束、印 height 摘要、讓 server 端 link 時間前進（重送請求，§9.1 300 ms）、
// 送出晚到的 datagram。跟開發板的時間前進一樣 50 ms
constexpr int kTickPeriodMs = 50;

// delay 指令最多晚多久（只是擋掉打錯的數字）
constexpr long kMaxDelayMs = 60000;

// 一個 datagram 最多 1200 bytes（§9.1），收的緩衝留大一點，太長的照樣收進來再由解碼擋掉
constexpr std::size_t kReceiveBufferBytes = 2048;

// 一次從 stdin 讀多少 bytes
constexpr std::size_t kCommandReadBytes = 256;

// 跟開發板之間的 UDP：綁設定檔的 server_port 收開發板的訊息（開發板 → server），
// 請求和 ack 送到 board_host 的 command_port（server → 開發板，§9.1）
class BoardSocket {
public:
    explicit BoardSocket(const dev_board::Config::Network& network)
        : socket_(network.server_port, "server"), board_(network.board_host, network.command_port, "board") {}

    pollfd poll_entry() const { return {socket_.fd(), POLLIN, 0}; }

    // 收一個 datagram；沒有資料、或被訊號中斷時回空的
    std::optional<dev_board::link::Datagram> receive() const {
        dev_board::link::Datagram buffer(kReceiveBufferBytes);
        const ssize_t size = recv(socket_.fd(), buffer.data(), buffer.size(), 0);
        if (size < 0) {
            if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                std::fprintf(stderr, "recv: %s\n", std::strerror(errno));
            }
            return std::nullopt;
        }
        buffer.resize(static_cast<std::size_t>(size));
        return buffer;
    }

    void send(const dev_board::link::Datagram& datagram) { board_.send(socket_, datagram.data(), datagram.size()); }

private:
    dev_board::program::UdpSocket socket_;
    dev_board::program::UdpDestination board_;
};

std::string timestamp_text(const std::optional<std::uint64_t>& timestamp_ms) {
    return timestamp_ms ? std::to_string(*timestamp_ms) : "null";
}

// 公尺印成文字的緩衝：最長的 float（含負號）用 %.3f 印出來是 44 字元，再加結尾的 0
constexpr std::size_t kMetresTextBytes = 48;

// 公尺印到公釐；沒有值印 null（§9.3 的寫法）
std::string metres_text(const std::optional<double>& metres) {
    if (!metres) {
        return "null";
    }
    char text[kMetresTextBytes];
    std::snprintf(text, sizeof(text), "%.3f", *metres);
    return text;
}

template <typename Reason>
std::string reason_text(const std::optional<Reason>& reason) {
    return reason ? std::string(dev_board::to_string(*reason)) : "null";
}

// counts 印成 {原因:數量,…}，照 enum 的順序
template <typename Reason>
std::string counts_text(const std::map<Reason, int>& counts) {
    std::string text = "{";
    for (const auto& [reason, count] : counts) {
        if (text.size() > 1) {
            text += ",";
        }
        text += std::string(dev_board::to_string(reason)) + ":" + std::to_string(count);
    }
    return text + "}";
}

// 推薦點的位置欄位（§9.2）
std::string point_text(const dev_board::DropPoint& point) {
    return " pixel_u=" + std::to_string(point.pixel_u) + " pixel_v=" + std::to_string(point.pixel_v) +
           " forward_m=" + metres_text(point.forward_m) + " right_m=" + metres_text(point.right_m) +
           " north_m=" + metres_text(point.north_m) + " east_m=" + metres_text(point.east_m) +
           " down_m=" + metres_text(point.down_m) + " depth_m=" + metres_text(point.depth_m) +
           " height_diff_m=" + metres_text(point.height_diff_m);
}

// 結果共同的欄位（§9.2）
template <typename Result>
std::string result_text(const Result& result) {
    return " request_id=" + std::to_string(result.request_id) +
           " request_session_id=" + std::to_string(result.request_session_id) +
           " frame_timestamp=" + timestamp_text(result.frame_timestamp) + " ok=" + (result.ok ? "true" : "false");
}

// 每種 payload 印成「type 欄位=值…」，enum 用 spec 的字串（核心和 link 的 to_string，G-3）。
// ok=false 時不印位置欄位、ok=true 時不印 counts（§9.2 不送）
struct DescribePayload {
    std::string operator()(const dev_board::link::Ack& ack) const {
        return "ack ack_type=" + std::string(dev_board::link::to_string(ack.ack_type)) +
               " request_id=" + std::to_string(ack.request_id);
    }
    std::string operator()(const dev_board::link::DropSuggestion& suggestion) const {
        std::string text = "drop_suggestion" + result_text(suggestion);
        if (suggestion.point) {
            text += point_text(*suggestion.point);
        }
        text += " reason=" + reason_text(suggestion.reason);
        if (!suggestion.ok) {
            text += " counts=" + counts_text(suggestion.counts);
        }
        return text;
    }
    std::string operator()(const dev_board::link::DropCheck& check) const {
        std::string text = "drop_check" + result_text(check) + " reason=" + reason_text(check.reason);
        if (!check.ok) {
            text += " counts=" + counts_text(check.counts);
        }
        return text;
    }
    std::string operator()(const dev_board::link::Height& height) const {
        return "height agl=" + metres_text(height.agl);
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

// server 送出的一則：請求（推薦的 exclude_last 也印）和 ack，欄位名稱照 §9.2
struct DescribeServerPayload {
    std::string operator()(const dev_board::SuggestRequest& request) const {
        return std::string(dev_board::link::to_string(dev_board::link::AckType::suggest_request)) +
               (request.exclude_last ? " exclude_last=true" : "") + " request_id=" + std::to_string(request.request_id);
    }
    std::string operator()(const dev_board::CheckRequest& request) const {
        return std::string(dev_board::link::to_string(dev_board::link::AckType::check_request)) +
               " request_id=" + std::to_string(request.request_id);
    }
    std::string operator()(const dev_board::link::Ack& ack) const {
        return "ack ack_type=" + std::string(dev_board::link::to_string(ack.ack_type)) +
               " request_id=" + std::to_string(ack.request_id);
    }
};

// height 的螢幕摘要多久印一次（M2 04 使用者決定 O1：螢幕每秒一行，檔案每則一行）
constexpr std::chrono::seconds kHeightSummaryPeriod{1};

// 一段時間內收到的 height：螢幕只印摘要，正常時一秒約 30 則，逐則印會把 heartbeat 洗掉（M2 spec Q7）
class HeightSummary {
public:
    void add(const dev_board::link::Height& height) {
        ++count_;
        if (!height.agl) {
            ++absent_;
        }
        last_agl_ = height.agl;
    }

    // 距離上一次印超過 kHeightSummaryPeriod 時印一行並重新計數
    void print_if_due(Clock::time_point now, double elapsed_s) {
        if (now - printed_at_ >= kHeightSummaryPeriod) {
            print(now, elapsed_s);
        }
    }

    // 這段時間有收到就印一行，重新計數。結束時也呼叫，最後不到 1 秒的也印出來（M2 04 review A2）
    void print(Clock::time_point now, double elapsed_s) {
        if (count_ > 0) {
            std::printf("[%8.3f s] height x%d (agl null x%d), last agl=%s\n", elapsed_s, count_, absent_,
                        metres_text(last_agl_).c_str());
            std::fflush(stdout);
        }
        printed_at_ = now;
        count_ = 0;
        absent_ = 0;
    }

private:
    Clock::time_point printed_at_{};
    int count_ = 0;
    int absent_ = 0;
    std::optional<double> last_agl_;
};

// 指令列：一行一個指令（M2 spec Q7）
constexpr const char* kCommandHelp = "commands: suggest, next, check, drop, delay <ms>, restart";

class FakeServer {
public:
    FakeServer(const dev_board::Config& config, const std::string& log_path)
        // 先綁 port 再開檔：已經有假 server 在跑時，綁不到就結束，不會清掉它正在寫的檔案
        : socket_(config.network), log_path_(log_path), session_id_(dev_board::program::random_session_id()), server_(session_id_),
          start_(Clock::now()) {
        log_.open(log_path);
        if (!log_) {
            throw std::runtime_error("cannot write " + log_path);
        }
        std::printf("session_id %u, listening on UDP port %d, requests to %s:%d, writing %s\n%s\n", session_id_,
                    config.network.server_port, config.network.board_host.c_str(), config.network.command_port,
                    log_path.c_str(), kCommandHelp);
        std::fflush(stdout);
    }

    void run() {
        bool reading_commands = true;
        while (!dev_board::program::stop_requested()) {
            // stdin 關掉（EOF）之後只收開發板的訊息
            pollfd ready[] = {socket_.poll_entry(), {reading_commands ? STDIN_FILENO : -1, POLLIN, 0}};
            const int count = poll(ready, std::size(ready), kTickPeriodMs);
            if (count < 0 && errno != EINTR) {
                std::fprintf(stderr, "poll: %s\n", std::strerror(errno));
            }
            heights_.print_if_due(Clock::now(), elapsed_s());
            tick();
            if (count > 0 && ready[1].revents != 0) {
                reading_commands = command();
            }
            if (count > 0 && ready[0].revents != 0) {
                if (const std::optional<dev_board::link::Datagram> datagram = socket_.receive()) {
                    receive(*datagram);
                }
            }
        }
        heights_.print(Clock::now(), elapsed_s());
    }

private:
    // 一則晚 N ms 才送的 datagram（delay 指令）
    struct Delayed {
        Clock::time_point due;
        dev_board::link::Datagram datagram;
    };

    // 時間前進：server 端 link 要重送的請求（§9.1）送出，到期的晚到 datagram 送出
    void tick() {
        const Clock::time_point now = Clock::now();
        for (const dev_board::link::ServerLink::Request& request : server_.on_tick(now)) {
            transmit(request.datagram, describe_request("resent", request));
        }
        for (auto delayed = delayed_.begin(); delayed != delayed_.end();) {
            if (now >= delayed->due) {
                socket_.send(delayed->datagram);
                delayed = delayed_.erase(delayed);
            } else {
                ++delayed;
            }
        }
    }

    // 啟動後幾秒，螢幕上看頻率用；檔案不加
    double elapsed_s() const { return std::chrono::duration<double>(Clock::now() - start_).count(); }

    // 讀 stdin 收得到的部分，每個完整的一行當一個指令；stdin 到底了或讀不了回 false。
    // 不用 stdio 讀：一次貼上好幾行時，剩下的行會留在 stdio 的緩衝裡，poll 看不到
    bool command() {
        char bytes[kCommandReadBytes];
        const ssize_t size = read(STDIN_FILENO, bytes, sizeof(bytes));
        if (size < 0) {
            if (errno == EAGAIN || errno == EINTR) {
                return true;
            }
            // 讀不了的 stdin（例如只開了寫）poll 會一直說可讀：當成到底了，不然每次都再讀、再印（review A2）
            std::fprintf(stderr, "read stdin: %s; no more commands\n", std::strerror(errno));
            return false;
        }
        if (size == 0) {
            // 最後一行沒有換行（例如打完指令直接按 Ctrl-D）也照樣執行（QA S8）
            if (!pending_.empty()) {
                run_command(pending_);
                pending_.clear();
            }
            return false;
        }
        pending_.append(bytes, static_cast<std::size_t>(size));
        for (std::size_t end = pending_.find('\n'); end != std::string::npos; end = pending_.find('\n')) {
            run_command(pending_.substr(0, end));
            pending_.erase(0, end + 1);
        }
        return true;
    }

    void run_command(const std::string& line) {
        const std::size_t begin = line.find_first_not_of(" \t\r");
        const std::size_t word_end = begin == std::string::npos ? begin : line.find_first_of(" \t\r", begin);
        const std::string word = begin == std::string::npos ? "" : line.substr(begin, word_end - begin);
        const std::string argument =
            word_end == std::string::npos ? "" : line.substr(word_end, line.find_last_not_of(" \t\r") + 1 - word_end);
        if (word == "suggest") {
            send_request(server_.suggest(Clock::now()));
        } else if (word == "next") {
            send_request(server_.suggest_another(Clock::now()));
        } else if (word == "check") {
            send_request(server_.check(Clock::now()));
        } else if (word == "drop") {
            drop_next_ = true;
            say("next datagram will be dropped");
        } else if (word == "delay") {
            delay_command(argument);
        } else if (word == "restart") {
            restart();
        } else if (!word.empty()) {
            std::printf("unknown command '%s'; %s\n", word.c_str(), kCommandHelp);
            std::fflush(stdout);
        }
    }

    // delay <ms>：下一則要送的晚 N ms 才送，其他照常送（M2 spec Q7）
    void delay_command(const std::string& argument) {
        char* end = nullptr;
        const long ms = std::strtol(argument.c_str(), &end, 10);
        const bool valid = !argument.empty() && end != argument.c_str() &&
                           end[std::strspn(end, " \t\r")] == '\0' && ms > 0 && ms <= kMaxDelayMs;
        if (!valid) {
            say("delay needs a number of milliseconds, 1 to " + std::to_string(kMaxDelayMs));
            return;
        }
        delay_next_ = std::chrono::milliseconds(ms);
        say("next datagram will be delayed " + std::to_string(ms) + " ms");
    }

    // restart：換新的 session_id，seq 和 request_id 從頭開始，就像 server 重啟（§9.1，M2 spec Q7）
    void restart() {
        session_id_ = dev_board::program::random_session_id();
        server_ = dev_board::link::ServerLink(session_id_);
        say("restarted: session_id " + std::to_string(session_id_));
    }

    void say(const std::string& text) const {
        std::printf("[%8.3f s] %s\n", elapsed_s(), text.c_str());
        std::fflush(stdout);
    }

    // 請求印成「verb 訊息名稱 欄位」，名稱和欄位照 §9.2
    std::string describe_request(const char* verb, const dev_board::link::ServerLink::Request& request) const {
        return std::string(verb) + " " + std::visit(DescribeServerPayload{}, request.payload);
    }

    void send_request(const dev_board::link::ServerLink::Request& request) {
        transmit(request.datagram, describe_request("sent", request));
    }

    // 送出一則 datagram：drop 指令讓它不送，delay 指令讓它晚到（M2 spec Q7）。text 是印出來的內容，空的不印
    void transmit(const dev_board::link::Datagram& datagram, const std::string& text) {
        if (drop_next_) {
            drop_next_ = false;
            say("dropped " + (text.empty() ? "an ack" : text));
            return;
        }
        if (delay_next_) {
            delayed_.push_back({Clock::now() + *delay_next_, datagram});
            say("delayed " + std::to_string(delay_next_->count()) + " ms: " + (text.empty() ? "an ack" : text));
            delay_next_.reset();
            return;
        }
        socket_.send(datagram);
        if (!text.empty()) {
            say(text);
        }
    }

    // 收到開發板的一則：印一行、寫檔；結果回 ack（server 端 link 決定）
    void receive(const dev_board::link::Datagram& datagram) {
        const dev_board::link::ServerLink::Received received = server_.on_datagram(datagram, Clock::now());
        if (!received.message) {
            std::fprintf(stderr, "undecodable datagram: %zu bytes\n", datagram.size());
            return;
        }
        const std::string line = describe(*received.message);
        if (!received.accepted) {
            // §9.1 丟掉的：只印，不寫檔，也不算進 height 摘要
            say("discarded " + line);
        } else if (const auto* height = std::get_if<dev_board::link::Height>(&received.message->payload)) {
            heights_.add(*height);
        } else {
            say(line);
        }
        if (received.accepted) {
            log_ << line << '\n' << std::flush;
            if (!log_) {
                // 檔案是拿來逐筆比對的（M2 spec user story 14），少寫了就不能當紀錄用：停下來報錯
                throw std::runtime_error("cannot write " + log_path_);
            }
        }
        for (const dev_board::link::Datagram& ack : received.to_board) {
            transmit(ack, "");
        }
    }

    BoardSocket socket_;
    std::string pending_;  // stdin 讀到、還沒湊滿一行的
    std::string log_path_;
    std::ofstream log_;
    std::uint32_t session_id_;  // §9.1：每次啟動隨機產生，結果的 request_session_id 要等於它
    dev_board::link::ServerLink server_;
    bool drop_next_ = false;  // drop 指令：下一則要送的不送
    std::optional<std::chrono::milliseconds> delay_next_;  // delay 指令：下一則要送的晚這麼久
    std::vector<Delayed> delayed_;
    Clock::time_point start_;
    HeightSummary heights_;
};

}  // namespace

int main(int argc, char** argv) {
    if (argc != 3) {
        std::fprintf(stderr, "usage: %s <config.json> <log file>\n", argv[0]);
        return 2;
    }
    dev_board::program::handle_stop_signals();
    try {
        FakeServer(dev_board::load_config(argv[1]), argv[2]).run();
    } catch (const dev_board::ConfigError& error) {
        std::fprintf(stderr, "config error: %s\n", error.what());
        return 1;
    } catch (const std::runtime_error& error) {
        std::fprintf(stderr, "error: %s\n", error.what());
        return 1;
    }
    return 0;
}
