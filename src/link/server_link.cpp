#include "link/server_link.h"

#include <chrono>
#include <utility>
#include <variant>

#include "link/reliability.h"
#include "link/wire.h"

namespace dev_board::link {

namespace {

// §9.1 ack 後 2.5 秒沒有結果，用同一個 request_id 再送一次
constexpr std::chrono::milliseconds kResultWaitMs{2500};

// 收到結果時回的 ack（§9.1）；其他訊息不回
struct AckFor {
    std::optional<Ack> operator()(const DropSuggestion& suggestion) const {
        return Ack{AckType::drop_suggestion, suggestion.request_id};
    }
    std::optional<Ack> operator()(const DropCheck& check) const { return Ack{AckType::drop_check, check.request_id}; }
    template <typename Other>
    std::optional<Ack> operator()(const Other&) const {
        return std::nullopt;
    }
};

}  // namespace

ServerLink::ServerLink(std::uint32_t session_id) : session_id_(session_id) {}

ServerLink::Received ServerLink::on_datagram(const Datagram& datagram, Now now) {
    Received received{wire::decode_board_message(datagram), true, {}};
    if (!received.message) {
        return received;
    }
    const BoardMessage& message = *received.message;
    // §9.1：開發板的 session_id 換了就是重啟了，清掉記住的 seq
    if (board_session_ && *board_session_ != message.envelope.session_id) {
        last_height_seq_.reset();
        last_heartbeat_seq_.reset();
    }
    board_session_ = message.envelope.session_id;
    if (const std::optional<Ack> ack = std::visit(AckFor{}, message.payload)) {
        received.to_board.push_back(encode(*ack));
    }
    if (const auto* board_ack = std::get_if<Ack>(&message.payload)) {
        on_board_ack(*board_ack, now);
    } else if (const auto* suggestion = std::get_if<DropSuggestion>(&message.payload)) {
        received.accepted = take_result(suggest_, suggestion->request_id, suggestion->request_session_id);
    } else if (const auto* check = std::get_if<DropCheck>(&message.payload)) {
        received.accepted = take_result(check_, check->request_id, check->request_session_id);
    } else {
        // §9.1：只有 height、heartbeat 用 seq 去舊，比上一則舊就丟掉
        std::optional<std::uint32_t>& last =
            std::holds_alternative<Height>(message.payload) ? last_height_seq_ : last_heartbeat_seq_;
        received.accepted = !last || message.envelope.seq >= *last;
        if (received.accepted) {
            last = message.envelope.seq;
        }
    }
    return received;
}

// 開發板回的 ack 只會是請求的（suggest_request、check_request）；request_id 不是正在等的就不理
void ServerLink::on_board_ack(const Ack& ack, Now now) {
    std::optional<Awaited>* awaited = nullptr;
    if (ack.ack_type == AckType::suggest_request) {
        awaited = &suggest_;
    } else if (ack.ack_type == AckType::check_request) {
        awaited = &check_;
    }
    if (awaited && *awaited && (*awaited)->request_id == ack.request_id && !(*awaited)->acked_at) {
        (*awaited)->acked_at = now;
    }
}

// §9.1：不是正在等的 request_id、或 request_session_id 不是這個 server 的，內容丟掉
bool ServerLink::take_result(std::optional<Awaited>& awaited, std::uint32_t request_id,
                             std::uint32_t request_session_id) {
    if (!awaited || awaited->request_id != request_id || request_session_id != session_id_) {
        return false;
    }
    awaited.reset();
    return true;
}

std::vector<ServerLink::Request> ServerLink::on_tick(Now now) {
    std::vector<Request> to_board;
    resend(suggest_, now, to_board);
    resend(check_, now, to_board);
    return to_board;
}

void ServerLink::resend(std::optional<Awaited>& awaited, Now now, std::vector<Request>& to_board) {
    if (!awaited) {
        return;
    }
    if (!awaited->acked_at) {
        resend_unacked(*awaited, now, to_board);
    } else {
        ask_again(*awaited, now, to_board);
    }
}

// §9.1：請求 300 ms 內沒收到 ack 就重送，最多 3 次
void ServerLink::resend_unacked(Awaited& awaited, Now now, std::vector<Request>& to_board) {
    if (awaited.resends < kMaxResends && now >= awaited.sent_at + kResendPeriodMs) {
        ++awaited.resends;
        awaited.sent_at = now;
        to_board.push_back({awaited.request_id, encode(awaited.request), awaited.request});
    }
}

// §9.1：ack 後 2.5 秒沒有結果，用同一個 request_id 再送一次。再問的請求跟一般請求一樣：
// 沒收到 ack 就照 300 ms 重送，最多 3 次（M2 06 使用者決定）
void ServerLink::ask_again(Awaited& awaited, Now now, std::vector<Request>& to_board) {
    if (!awaited.asked_again && now >= *awaited.acked_at + kResultWaitMs) {
        awaited.asked_again = true;
        awaited.acked_at.reset();
        awaited.resends = 0;
        awaited.sent_at = now;
        to_board.push_back({awaited.request_id, encode(awaited.request), awaited.request});
    }
}

ServerLink::Request ServerLink::suggest(Now now) { return request(SuggestRequest{request_id_, false}, suggest_, now); }

// §8.8 換一個：先排除上一次推薦的點
ServerLink::Request ServerLink::suggest_another(Now now) {
    return request(SuggestRequest{request_id_, true}, suggest_, now);
}

ServerLink::Request ServerLink::check(Now now) { return request(CheckRequest{request_id_}, check_, now); }

ServerLink::Request ServerLink::request(ServerMessage::Payload payload, std::optional<Awaited>& awaited, Now now) {
    const std::uint32_t request_id = request_id_++;
    // 取代同一類正在等的舊請求：舊的不再重送，結果也不收（§9.1）
    awaited = Awaited{request_id, payload, now, 0, std::nullopt, false};
    return {request_id, encode(payload), std::move(payload)};
}

// §9.1：server 沒有 sim time，timestamp 送「沒有值」
Datagram ServerLink::encode(ServerMessage::Payload payload) {
    return wire::encode(ServerMessage{{session_id_, seq_++, std::nullopt}, std::move(payload)});
}

}  // namespace dev_board::link
