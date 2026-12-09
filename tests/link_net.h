#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

#include "core/config.h"
#include "core/decision_core.h"
#include "link/board_link.h"
#include "link/messages.h"
#include "link/server_link.h"
#include "link/wire.h"
#include "link_test_support.h"
#include "synthetic/synthetic_depth.h"

// 開發板端 link 和 server 端 link 之間的記憶體通道（M2 spec Testing Decisions）：測試可以讓指定的一則掉包、
// 晚到、重複（對調順序就是讓前面的一則晚到）。時間用整數毫秒從 0 開始，不 sleep（E-4）
namespace test_support {

enum class Direction { to_board, to_server };

inline dev_board::Now at(std::int64_t ms) { return dev_board::Now{} + std::chrono::milliseconds(ms); }

// 通道裡一則 datagram 的種類，給掉包、延遲的條件用
using Matcher = std::function<bool(const dev_board::link::Datagram&)>;

// 開發板送給 server 的 payload 是 Payload 這一種（Ack 要再指定 ack_type，見 board_ack）
template <typename Payload>
Matcher board_sends() {
    return [](const dev_board::link::Datagram& datagram) {
        const std::optional<dev_board::link::BoardMessage> message = dev_board::link::wire::decode_board_message(datagram);
        return message && std::holds_alternative<Payload>(message->payload);
    };
}

// server 送給開發板的 payload 是 Payload 這一種
template <typename Payload>
Matcher server_sends() {
    return [](const dev_board::link::Datagram& datagram) {
        const std::optional<dev_board::link::ServerMessage> message = dev_board::link::wire::decode_server_message(datagram);
        return message && std::holds_alternative<Payload>(message->payload);
    };
}

inline Matcher board_ack(dev_board::link::AckType type) {
    return [type](const dev_board::link::Datagram& datagram) {
        const std::optional<dev_board::link::BoardMessage> message = dev_board::link::wire::decode_board_message(datagram);
        const auto* ack = message ? std::get_if<dev_board::link::Ack>(&message->payload) : nullptr;
        return ack && ack->ack_type == type;
    };
}

inline Matcher server_ack(dev_board::link::AckType type) {
    return [type](const dev_board::link::Datagram& datagram) {
        const std::optional<dev_board::link::ServerMessage> message = dev_board::link::wire::decode_server_message(datagram);
        const auto* ack = message ? std::get_if<dev_board::link::Ack>(&message->payload) : nullptr;
        return ack && ack->ack_type == type;
    };
}

template <typename Message>
struct Sent {
    std::int64_t ms;  // 送出的時間
    Message message;
};

struct Net {
    static constexpr std::uint32_t kBoardSession = 0x12345678;
    static constexpr std::uint32_t kServerSession = 0x9abcdef0;

    explicit Net(const dev_board::Config& board_config) : config(board_config) {
        board.emplace(config, kBoardSession);
        server.emplace(kServerSession);
    }

    dev_board::Config config;
    std::optional<dev_board::link::BoardLink> board;
    std::optional<dev_board::link::ServerLink> server;

    // 兩邊各自「送出」的每一則（掉包、延遲之前），照送出的順序
    std::vector<Sent<dev_board::link::BoardMessage>> board_sent;
    std::vector<Sent<dev_board::link::ServerMessage>> server_sent;
    // server 端 link 收到的：收下的、和依 §9.1 丟掉的
    std::vector<dev_board::link::BoardMessage> accepted;
    std::vector<dev_board::link::BoardMessage> discarded;

    // 下一則（或接下來 count 則）符合條件的：掉包、晚 delay_ms 到、送兩次
    void drop(Direction direction, Matcher matches, int count = 1) {
        faults_.push_back({direction, std::move(matches), Action::drop, 0, count});
    }
    void delay(Direction direction, Matcher matches, std::int64_t delay_ms, int count = 1) {
        faults_.push_back({direction, std::move(matches), Action::delay, delay_ms, count});
    }
    void duplicate(Direction direction, Matcher matches, int count = 1) {
        faults_.push_back({direction, std::move(matches), Action::duplicate, 0, count});
    }

    // PX4 和深度照 30 FPS 的樣子持續送（每 100 ms 一幀，前後 10 ms 各一筆姿態、位置），從現在開始
    void stream(const dev_board::synthetic::Pose& pose) { pose_ = pose; }

    // server 按一個按鈕：請求送進通道
    dev_board::link::ServerLink::Request press_suggest() { return press(server->suggest(at(now_ms_))); }
    dev_board::link::ServerLink::Request press_suggest_another() { return press(server->suggest_another(at(now_ms_))); }
    dev_board::link::ServerLink::Request press_check() { return press(server->check(at(now_ms_))); }
    // 已經編好的請求再送一次（重複送達，或 server 之外的人編的 datagram）
    dev_board::link::ServerLink::Request press(const dev_board::link::ServerLink::Request& request) {
        const std::optional<dev_board::link::ServerMessage> message =
            dev_board::link::wire::decode_server_message(request.datagram);
        server_sent.push_back({now_ms_, *message});
        send(Direction::to_board, request.datagram);
        return request;
    }

    // 時間走到 end_ms：每 10 ms 一步，server 每步時間前進，開發板每 50 ms 時間前進（開發板程式一樣）
    void run_to(std::int64_t end_ms) {
        while (now_ms_ < end_ms) {
            now_ms_ += kStepMs;
            deliver_due();
            feed_streams();
            if (now_ms_ % kBoardTickMs == 0) {
                board_out(board->on_tick(at(now_ms_)));
            }
            std::vector<dev_board::link::Datagram> resent;
            for (const dev_board::link::ServerLink::Request& request : server->on_tick(at(now_ms_))) {
                resent.push_back(request.datagram);
            }
            send_all(Direction::to_board, resent);
            deliver_due();
        }
    }

    std::int64_t now_ms() const { return now_ms_; }

    // 開發板送出的某一種 payload，照順序
    template <typename Payload>
    std::vector<Sent<Payload>> board_sent_of() const {
        std::vector<Sent<Payload>> found;
        for (const Sent<dev_board::link::BoardMessage>& sent : board_sent) {
            if (const auto* payload = std::get_if<Payload>(&sent.message.payload)) {
                found.push_back({sent.ms, *payload});
            }
        }
        return found;
    }

    // server 送出的某一種 payload，照順序
    template <typename Payload>
    std::vector<Sent<Payload>> server_sent_of() const {
        std::vector<Sent<Payload>> found;
        for (const Sent<dev_board::link::ServerMessage>& sent : server_sent) {
            if (const auto* payload = std::get_if<Payload>(&sent.message.payload)) {
                found.push_back({sent.ms, *payload});
            }
        }
        return found;
    }

    // server 收下的某一種 payload，照順序
    template <typename Payload>
    std::vector<Payload> accepted_of() const {
        std::vector<Payload> found;
        for (const dev_board::link::BoardMessage& message : accepted) {
            if (const auto* payload = std::get_if<Payload>(&message.payload)) {
                found.push_back(*payload);
            }
        }
        return found;
    }

private:
    static constexpr std::int64_t kStepMs = 10;
    static constexpr std::int64_t kBoardTickMs = 50;
    static constexpr std::int64_t kFramePeriodMs = 100;

    enum class Action { drop, delay, duplicate };
    struct Fault {
        Direction direction;
        Matcher matches;
        Action action;
        std::int64_t delay_ms;
        int remaining;
    };
    struct InFlight {
        Direction direction;
        dev_board::link::Datagram datagram;
    };

    // 通道：先看有沒有符合的條件，沒有就馬上到（同一個時間，排在後面）
    void send(Direction direction, const dev_board::link::Datagram& datagram) {
        for (Fault& fault : faults_) {
            if (fault.remaining > 0 && fault.direction == direction && fault.matches(datagram)) {
                --fault.remaining;
                switch (fault.action) {
                    case Action::drop:
                        return;
                    case Action::delay:
                        enqueue(now_ms_ + fault.delay_ms, {direction, datagram});
                        return;
                    case Action::duplicate:
                        enqueue(now_ms_, {direction, datagram});
                        enqueue(now_ms_, {direction, datagram});
                        return;
                }
            }
        }
        enqueue(now_ms_, {direction, datagram});
    }

    void send_all(Direction direction, const std::vector<dev_board::link::Datagram>& datagrams) {
        for (const dev_board::link::Datagram& datagram : datagrams) {
            if (direction == Direction::to_server) {
                board_sent.push_back({now_ms_, *dev_board::link::wire::decode_board_message(datagram)});
            } else if (const auto message = dev_board::link::wire::decode_server_message(datagram)) {
                server_sent.push_back({now_ms_, *message});
            }
            send(direction, datagram);
        }
    }

    void board_out(const std::vector<dev_board::link::Datagram>& datagrams) {
        send_all(Direction::to_server, datagrams);
    }

    void enqueue(std::int64_t due_ms, InFlight item) { in_flight_.emplace(std::make_pair(due_ms, order_++), std::move(item)); }

    // 到期的依序送到：送到的過程中新送出的（同一個時間到的）也在這次送完
    void deliver_due() {
        while (!in_flight_.empty() && in_flight_.begin()->first.first <= now_ms_) {
            InFlight item = std::move(in_flight_.begin()->second);
            in_flight_.erase(in_flight_.begin());
            if (item.direction == Direction::to_server) {
                const dev_board::link::ServerLink::Received received = server->on_datagram(item.datagram, at(now_ms_));
                if (received.message) {
                    (received.accepted ? accepted : discarded).push_back(*received.message);
                }
                send_all(Direction::to_board, received.to_board);
            } else {
                board_out(board->on_server_datagram(item.datagram.data(), item.datagram.size(), at(now_ms_)));
            }
        }
    }

    void feed_streams() {
        if (!pose_) {
            return;
        }
        const std::int64_t phase = now_ms_ % kFramePeriodMs;
        const auto sim_ms = static_cast<std::uint32_t>(now_ms_);
        if (phase == kFramePeriodMs - kStepMs || phase == kStepMs) {
            const Bytes attitude = attitude_bytes(sim_ms, *pose_);
            board_out(board->on_mavlink(attitude.data(), attitude.size(), at(now_ms_)));
            const Bytes position = position_bytes(sim_ms, *pose_);
            board_out(board->on_mavlink(position.data(), position.size(), at(now_ms_)));
        } else if (phase == 0) {
            const Bytes frame = depth_frame_bytes(config, ++frame_id_, static_cast<std::uint64_t>(now_ms_), *pose_);
            board_out(board->on_tcp_bytes(frame.data(), frame.size(), at(now_ms_)).to_server);
        }
    }

    std::int64_t now_ms_ = 0;
    std::uint64_t order_ = 0;
    std::uint32_t frame_id_ = 0;
    std::optional<dev_board::synthetic::Pose> pose_;
    std::vector<Fault> faults_;
    std::map<std::pair<std::int64_t, std::uint64_t>, InFlight> in_flight_;
};

}  // namespace test_support
