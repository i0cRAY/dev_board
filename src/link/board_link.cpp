#include "link/board_link.h"

#include <algorithm>
#include <chrono>
#include <limits>
#include <utility>
#include <variant>

#include "link/px4_mavlink.h"
#include "link/wire.h"

namespace dev_board::link {

namespace {

// §9.2 heartbeat 1 Hz
constexpr std::chrono::milliseconds kHeartbeatPeriodMs{1000};

// §9.2 fps 數「最近 1 秒」的幀
constexpr std::chrono::milliseconds kFpsWindowMs{1000};

}  // namespace

BoardLink::BoardLink(const Config& config, std::uint32_t session_id)
    : core_(config), depth_(config.camera.depth), session_id_(session_id) {}

TcpOutcome BoardLink::on_tcp_bytes(const std::uint8_t* data, std::size_t size, Now now) {
    const depth::Reader::Read read = depth_.feed(data, size);
    TcpOutcome outcome{read.corrupt, read.frames, {}};
    feed_requests(outcome.to_server);
    // §9.2 fps：最近 1 秒從 TCP 切出的幀數，被丟掉的舊幀也算（M2 spec「heartbeat」）
    frames_at_.insert(frames_at_.end(), static_cast<std::size_t>(read.frames), now);
    if (read.newest) {
        // §9.1 timestamp：最後一次已知的 sim time
        sim_time_ms_ = read.newest->timestamp_ms;
        send_results(core_.on_depth(*read.newest, now), outcome.to_server);
    }
    return outcome;
}

std::vector<Datagram> BoardLink::on_mavlink(const std::uint8_t* data, std::size_t size, Now now) {
    std::vector<Datagram> to_server;
    feed_requests(to_server);
    for (const px4::Sample& sample : px4::parse(data, size)) {
        send_results(std::visit(FeedCore{*this, now}, sample), to_server);
    }
    return to_server;
}

Results BoardLink::FeedCore::operator()(const Attitude& attitude) const {
    // §9.1 timestamp：最後一次已知的 sim time，PX4 的時間跟深度幀同一個零點
    link.sim_time_ms_ = attitude.time_boot_ms;
    return link.core_.on_attitude(attitude, now);
}

Results BoardLink::FeedCore::operator()(const Position& position) const {
    link.sim_time_ms_ = position.time_boot_ms;
    return link.core_.on_position(position, now);
}

std::vector<Datagram> BoardLink::on_server_datagram(const std::uint8_t* data, std::size_t size, Now now) {
    std::vector<Datagram> to_server;
    const std::optional<ServerMessage> message = wire::decode_server_message(Datagram(data, data + size));
    if (message) {
        std::visit(HandleServer{*this, message->envelope.session_id, now, to_server}, message->payload);
    }
    return to_server;
}

// §9.1：請求馬上回 ack。交給核心排到下一個事件：推薦要算一陣子，ack 不能等它（QA S9）
void BoardLink::HandleServer::operator()(const SuggestRequest& request) const {
    to_server.push_back(link.encode(Ack{AckType::suggest_request, request.request_id}));
    link.requests_.push_back({request, session_id, now});
}

void BoardLink::HandleServer::operator()(const CheckRequest& request) const {
    to_server.push_back(link.encode(Ack{AckType::check_request, request.request_id}));
    link.requests_.push_back({request, session_id, now});
}

// 排著的請求照收到的順序、用收到時的「現在」交給核心：核心看到的事件順序和時間跟馬上交給它一樣
void BoardLink::feed_requests(std::vector<Datagram>& to_server) {
    for (const Queued& queued : requests_) {
        std::visit(FeedRequest{*this, queued.session_id, queued.now, to_server}, queued.request);
    }
    requests_.clear();
}

// 新的推薦請求一定取代等待中的，重送的也重算（decision_core.h）：之後的推薦結果都是這一個的
void BoardLink::FeedRequest::operator()(const SuggestRequest& request) const {
    link.suggestion_ = {request.request_id, session_id};
    link.send_results(link.core_.on_suggest_request(request, now), to_server);
}

// 核心只接受比等待中的確認大的 request_id；等待中的已經該回時先回它，新的接著等（decision_core.h）
void BoardLink::FeedRequest::operator()(const CheckRequest& request) const {
    const Asked prior = link.check_;
    const bool waiting = link.check_waiting_;
    const Results results = link.core_.on_check_request(request, now);
    const bool prior_answered = waiting && results.drop_check && results.drop_check->request_id == prior.request_id;
    const bool accepted = prior_answered || !waiting || request.request_id > prior.request_id;
    // 這次回的確認結果是舊的就照 check_ 送出後才換成新的；是新的（資料過期馬上回）就先換
    if (accepted && !prior_answered) {
        link.check_ = {request.request_id, session_id};
        link.check_waiting_ = true;
    }
    link.send_results(results, to_server);
    if (prior_answered) {
        link.check_ = {request.request_id, session_id};
        link.check_waiting_ = true;
    }
}

// server 收到結果的 ack：用來停止重送結果（§9.1），重送在 M2 06
void BoardLink::HandleServer::operator()(const Ack&) const {}

void BoardLink::on_tcp_disconnected(Now) { depth_.reset(); }

void BoardLink::on_tcp_connected(Now) { depth_.reset(); }

// M2 spec「height」：核心回一個高度就送一個，不另外限速
void BoardLink::send_results(const Results& results, std::vector<Datagram>& to_server) {
    if (results.height) {
        to_server.push_back(encode(Height{results.height->agl}));
    }
    if (const std::optional<dev_board::DropSuggestion>& s = results.drop_suggestion) {
        to_server.push_back(encode(DropSuggestion{s->request_id, suggestion_.session_id, s->frame_timestamp, s->ok,
                                                  s->point, s->reason, s->counts}));
    }
    if (const std::optional<dev_board::DropCheck>& c = results.drop_check) {
        to_server.push_back(
            encode(DropCheck{c->request_id, check_.session_id, c->frame_timestamp, c->ok, c->reason, c->counts}));
        check_waiting_ = false;
    }
}

Datagram BoardLink::encode(BoardMessage::Payload payload) {
    return wire::encode(BoardMessage{{session_id_, seq_++, sim_time_ms_}, std::move(payload)});
}

std::vector<Datagram> BoardLink::on_tick(Now now) {
    std::vector<Datagram> to_server;
    feed_requests(to_server);
    const Results results = core_.on_tick(now);
    send_results(results, to_server);
    if (next_heartbeat_ && now < *next_heartbeat_) {
        return to_server;
    }
    // 從上一次排定的時間往後排：時間前進每次晚一點時，間隔不會跟著變長。
    // 時間前進中斷超過一個週期時從現在重排，不補送
    next_heartbeat_ = next_heartbeat_ ? *next_heartbeat_ + kHeartbeatPeriodMs : now + kHeartbeatPeriodMs;
    if (*next_heartbeat_ <= now) {
        next_heartbeat_ = now + kHeartbeatPeriodMs;
    }
    // §9.2 heartbeat 的 state：核心在狀態不是 ok 時一定回 Height{null, state}，沒回高度就是 ok（decision_core.h）
    const DataState state = results.height ? results.height->state : DataState::ok;
    // 剛好 1 秒前的不算：每秒穩定 N 幀時數到的是 N
    while (!frames_at_.empty() && now - frames_at_.front() >= kFpsWindowMs) {
        frames_at_.pop_front();
    }
    // 暫定編碼的 fps 是 u16：超過上限送上限，不繞回小的數字
    const auto fps = static_cast<std::uint16_t>(
        std::min<std::size_t>(frames_at_.size(), std::numeric_limits<std::uint16_t>::max()));
    to_server.push_back(encode(Heartbeat{state, fps}));
    return to_server;
}

}  // namespace dev_board::link
