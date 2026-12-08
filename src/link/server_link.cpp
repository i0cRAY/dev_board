#include "link/server_link.h"

#include <utility>
#include <variant>

#include "link/wire.h"

namespace dev_board::link {

namespace {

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

ServerLink::Received ServerLink::on_datagram(const Datagram& datagram) {
    Received received{wire::decode_board_message(datagram), {}};
    if (received.message) {
        if (const std::optional<Ack> ack = std::visit(AckFor{}, received.message->payload)) {
            received.to_board.push_back(encode(*ack));
        }
    }
    return received;
}

ServerLink::Request ServerLink::suggest() { return request(SuggestRequest{request_id_, false}); }

// §8.8 換一個：先排除上一次推薦的點
ServerLink::Request ServerLink::suggest_another() { return request(SuggestRequest{request_id_, true}); }

ServerLink::Request ServerLink::check() { return request(CheckRequest{request_id_}); }

ServerLink::Request ServerLink::request(ServerMessage::Payload payload) {
    const std::uint32_t request_id = request_id_++;
    return {request_id, encode(std::move(payload))};
}

// §9.1：server 沒有 sim time，timestamp 送「沒有值」
Datagram ServerLink::encode(ServerMessage::Payload payload) {
    return wire::encode(ServerMessage{{session_id_, seq_++, std::nullopt}, std::move(payload)});
}

}  // namespace dev_board::link
