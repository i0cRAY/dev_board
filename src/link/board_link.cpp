#include "link/board_link.h"

#include <algorithm>
#include <chrono>
#include <limits>
#include <utility>
#include <variant>

#include "link/px4_mavlink.h"
#include "link/reliability.h"
#include "link/wire.h"

namespace dev_board::link {

namespace {

// §9.2 heartbeat 1 Hz
constexpr std::chrono::milliseconds kHeartbeatPeriodMs{1000};

// §9.2 fps 數「最近 1 秒」的幀
constexpr std::chrono::milliseconds kFpsWindowMs{1000};

// §9.1 結果快取：保留最近 16 筆
constexpr std::size_t kCachedResults = 16;

}  // namespace

BoardLink::BoardLink(const Config& config, std::uint32_t session_id)
    : core_(config), depth_(config.camera.depth), session_id_(session_id) {}

TcpOutcome BoardLink::on_tcp_bytes(const std::uint8_t* data, std::size_t size, Now now) {
    record(InputKind::tcp_bytes, now, data, size);
    const depth::Reader::Read read = depth_.feed(data, size);
    TcpOutcome outcome{read.corrupt, read.frames, {}};
    feed_requests(now, outcome.to_server);
    // §9.2 fps：最近 1 秒從 TCP 切出的幀數，被丟掉的舊幀也算（M2 spec「heartbeat」）
    frames_at_.insert(frames_at_.end(), static_cast<std::size_t>(read.frames), now);
    if (read.newest) {
        // §9.1 timestamp：最後一次已知的 sim time
        sim_time_ms_ = read.newest->timestamp_ms;
        send_results(core_.on_depth(*read.newest, now), now, outcome.to_server);
    }
    return outcome;
}

std::vector<Datagram> BoardLink::on_mavlink(const std::uint8_t* data, std::size_t size, Now now) {
    record(InputKind::mavlink, now, data, size);
    std::vector<Datagram> to_server;
    feed_requests(now, to_server);
    for (const px4::Sample& sample : px4::parse(data, size)) {
        send_results(std::visit(FeedCore{*this, now}, sample), now, to_server);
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
    record(InputKind::server_datagram, now, data, size);
    std::vector<Datagram> to_server;
    const std::optional<ServerMessage> message = wire::decode_server_message(Datagram(data, data + size));
    if (message) {
        note_server_session(message->envelope.session_id);
        std::visit(HandleServer{*this, message->envelope.session_id, now, to_server}, message->payload);
    }
    return to_server;
}

// §9.1：請求馬上回 ack。交給核心排到下一個事件：推薦要算一陣子，ack 不能等它（QA S9）
void BoardLink::HandleServer::operator()(const SuggestRequest& request) const {
    to_server.push_back(link.encode(Ack{AckType::suggest_request, request.request_id}));
    if (link.admit(AckType::drop_suggestion, request.request_id, link.newest_suggest_id_, now, to_server)) {
        link.requests_.push_back({request, session_id, now});
    }
}

void BoardLink::HandleServer::operator()(const CheckRequest& request) const {
    to_server.push_back(link.encode(Ack{AckType::check_request, request.request_id}));
    if (link.admit(AckType::drop_check, request.request_id, link.newest_check_id_, now, to_server)) {
        link.requests_.push_back({request, session_id, now});
    }
}

// §9.1：開發板用（session_id, request_id, type）去重。session_id 換了的時候 note_server_session 已經清掉記錄，
// 所以這裡只要比 request_id：已算完的（快取裡有）重送結果；還在算的、和比目前最大的還小的只有 ack
bool BoardLink::admit(AckType result_type, std::uint32_t request_id, std::optional<std::uint32_t>& newest, Now now,
                      std::vector<Datagram>& to_server) {
    for (Cached& cached : cache_) {
        if (cached.type == result_type && cached.request_id == request_id) {
            // 重送出去的結果也要 ack：從頭算 300 ms 重送、最多 3 次（M2 06 使用者決定）
            cached.acked = false;
            cached.resends = 0;
            cached.next_resend = now + kResendPeriodMs;
            to_server.push_back(encode(cached.result));
            return false;
        }
    }
    if (newest && request_id <= *newest) {
        return false;
    }
    newest = request_id;
    return true;
}

// §9.1：收到跟上次不同的 session_id = server 重啟了，清掉 request_id 的記錄和結果快取
void BoardLink::note_server_session(std::uint32_t session_id) {
    if (server_session_ && *server_session_ != session_id) {
        newest_suggest_id_.reset();
        newest_check_id_.reset();
        cache_.clear();
    }
    server_session_ = session_id;
}

// 排著的請求照收到的順序、用收到時的「現在」交給核心：核心看到的事件順序和時間跟馬上交給它一樣
void BoardLink::feed_requests(Now now, std::vector<Datagram>& to_server) {
    for (const Queued& queued : requests_) {
        std::visit(FeedRequest{*this, queued.session_id, queued.now, now, to_server}, queued.request);
    }
    requests_.clear();
}

// 新的推薦請求一定取代等待中的，重送的也重算（decision_core.h）：之後的推薦結果都是這一個的
void BoardLink::FeedRequest::operator()(const SuggestRequest& request) const {
    link.suggestion_ = {request.request_id, session_id};
    link.send_results(link.core_.on_suggest_request(request, received_at), sent_at, to_server);
}

// 先讓時間前進到收到請求的那一刻：等待中的確認該回的在這裡回（帶它自己的 session）。之後同一刻核心只照
// request_id 決定收不收：沒有等待中的、或比它大才取代，相同或比較小的不理（decision_core.h），
// 這次回的確認結果一定是新的這個的（資料過期馬上回）。不先前進的話，等待中的可能在 on_check_request 裡、
// 核心已經不理新的之後才收滿，新的只回了 ack，link 也猜錯核心等的是哪個（review R2-A1）
void BoardLink::FeedRequest::operator()(const CheckRequest& request) const {
    link.send_results(link.core_.on_tick(received_at), sent_at, to_server);
    if (!link.check_ || request.request_id > link.check_->request_id) {
        link.check_ = Asked{request.request_id, session_id};
    }
    link.send_results(link.core_.on_check_request(request, received_at), sent_at, to_server);
}

// server 收到結果的 ack：停止重送這個結果（§9.1）。ack 的 request_session_id 就是 server 目前的 session，
// 換 session 時 note_server_session 已經清掉舊的結果
void BoardLink::HandleServer::operator()(const Ack& ack) const {
    for (Cached& cached : link.cache_) {
        if (cached.type == ack.ack_type && cached.request_id == ack.request_id) {
            cached.acked = true;
        }
    }
}

void BoardLink::resend_unacked(Now now, std::vector<Datagram>& to_server) {
    for (Cached& cached : cache_) {
        if (!cached.acked && cached.resends < kMaxResends && now >= cached.next_resend) {
            ++cached.resends;
            cached.next_resend = now + kResendPeriodMs;
            to_server.push_back(encode(cached.result));
        }
    }
}

void BoardLink::record_to(RecordingWriter& writer) { recorder_ = &writer; }

void BoardLink::record(InputKind kind, Now now, const std::uint8_t* data, std::size_t size) {
    if (recorder_) {
        recorder_->write(kind, now, data, size);
    }
}

void BoardLink::on_tcp_disconnected(Now now) {
    record(InputKind::tcp_disconnected, now);
    depth_.reset();
}

void BoardLink::on_tcp_connected(Now now) {
    record(InputKind::tcp_connected, now);
    depth_.reset();
}

// M2 spec「height」：核心回一個高度就送一個，不另外限速
void BoardLink::send_results(const Results& results, Now now, std::vector<Datagram>& to_server) {
    if (results.height) {
        to_server.push_back(encode(Height{results.height->agl}));
    }
    if (const std::optional<dev_board::DropSuggestion>& s = results.drop_suggestion) {
        send_result(AckType::drop_suggestion, s->request_id, suggestion_.session_id,
                    DropSuggestion{s->request_id, suggestion_.session_id, s->frame_timestamp, s->ok, s->point,
                                   s->reason, s->counts},
                    now, to_server);
    }
    if (const std::optional<dev_board::DropCheck>& c = results.drop_check) {
        // 核心只會回等待中的確認，check_ 一定有值
        const std::uint32_t session_id = check_.value().session_id;
        send_result(AckType::drop_check, c->request_id, session_id,
                    DropCheck{c->request_id, session_id, c->frame_timestamp, c->ok, c->reason, c->counts}, now,
                    to_server);
        check_.reset();
    }
}

// 結果送出。請求是 server 目前的 session 的才記進快取，之後重複的請求可以重送（§9.1）；
// 上一個 session 的請求（server 重啟之前收到的）不記：它的 request_id 跟現在的 session 無關，server 也會丟掉它（§12）
void BoardLink::send_result(AckType type, std::uint32_t request_id, std::uint32_t request_session_id,
                            BoardMessage::Payload result, Now now, std::vector<Datagram>& to_server) {
    to_server.push_back(encode(result));
    if (request_session_id != server_session_) {
        return;
    }
    cache_.push_back({type, request_id, std::move(result), false, 0, now + kResendPeriodMs});
    if (cache_.size() > kCachedResults) {
        cache_.pop_front();
    }
}

Datagram BoardLink::encode(BoardMessage::Payload payload) {
    return wire::encode(BoardMessage{{session_id_, seq_++, sim_time_ms_}, std::move(payload)});
}

std::vector<Datagram> BoardLink::on_tick(Now now) {
    record(InputKind::tick, now);
    std::vector<Datagram> to_server;
    feed_requests(now, to_server);
    const Results results = core_.on_tick(now);
    send_results(results, now, to_server);
    resend_unacked(now, to_server);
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
