#include <doctest/doctest.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <utility>
#include <optional>
#include <variant>
#include <vector>

#include "core/config.h"
#include "link/board_link.h"
#include "link/server_link.h"
// server 送給開發板的 datagram 只有開發板端 link 會解，它不把解開的內容交出來。這裡直接用同一份編碼
// （M2 spec「暫定編碼」：只有 link 的一份實作）看 server 端 link 送了什麼
#include "link/wire.h"
#include "link_test_support.h"
#include "test_support.h"

// 推薦、換一個、確認：server 端 link 送請求，開發板端 link 回 ack 和結果，server 再回 ack
// （dev_board_spec.md §9.1、§9.2，M2 05）
using namespace dev_board;
using namespace test_support;

namespace {

constexpr const char* kConfigPath = "config/dev_board.json";
constexpr std::uint32_t kBoardSession = 0x12345678;
constexpr std::uint32_t kServerSession = 0x9abcdef0;

// 合成平地的深度只差在降採樣成整數公釐，位置欄位又是 f32（幾十公尺時約 4e-6 m），都比 5 mm 小得多（B-6）
constexpr double kToleranceM = 0.005;
constexpr double kPi = 3.14159265358979323846;

Now at(std::int64_t ms) { return Now{} + std::chrono::milliseconds(ms); }

// 開發板端 link 和 server 端 link 接在一起：一邊送出的馬上交給另一邊（記憶體通道，M2 spec Testing Decisions）
struct Pair {
    explicit Pair(const Config& board_config = load_config(kConfigPath))
        : config(board_config), board(board_config, kBoardSession), server(kServerSession) {}

    Config config;
    link::BoardLink board;
    link::ServerLink server;
    std::vector<link::BoardMessage> to_server;  // server 收到的，照順序
    std::vector<link::ServerMessage> to_board;  // server 送出的，照順序

    void mavlink(const Bytes& bytes, std::int64_t ms) {
        deliver(board.on_mavlink(bytes.data(), bytes.size(), at(ms)), ms);
    }
    void tcp(const Bytes& bytes, std::int64_t ms) {
        deliver(board.on_tcp_bytes(bytes.data(), bytes.size(), at(ms)).to_server, ms);
    }
    void tick(std::int64_t ms) { deliver(board.on_tick(at(ms)), ms); }
    // server 按一個按鈕。開發板這次只回 ack，請求在下一個事件交給核心
    std::uint32_t press(const link::ServerLink::Request& request, std::int64_t ms) {
        send_to_board(request.datagram, ms);
        return request.request_id;
    }
    // 按一個按鈕，同一個時間時間前進一次：推薦、確認的結果能馬上出來的話在這次送出
    std::uint32_t press_and_tick(const link::ServerLink::Request& request, std::int64_t ms) {
        const std::uint32_t request_id = press(request, ms);
        tick(ms);
        return request_id;
    }

    // PX4 停在 pose：姿態、位置在 sim time sim_ms − 10 和 + 10 夾住 sim_ms 的深度幀。本機時間跟 sim time 一樣。
    // vx、vy 是 PX4 的水平速度（北、東，公尺/秒）
    void hover(const synthetic::Pose& pose, std::uint32_t frame_id, std::int64_t sim_ms,
               const synthetic::Scene& scene = {}, float vx_mps = 0, float vy_mps = 0) {
        const auto before = static_cast<std::uint32_t>(sim_ms - 10);
        const auto after = static_cast<std::uint32_t>(sim_ms + 10);
        mavlink(attitude_bytes(before, pose), sim_ms - 10);
        mavlink(position_bytes(before, pose, vx_mps, vy_mps), sim_ms - 10);
        tcp(depth_frame_bytes(config, frame_id, static_cast<std::uint64_t>(sim_ms), pose, scene), sim_ms);
        mavlink(attitude_bytes(after, pose), sim_ms + 10);
        mavlink(position_bytes(after, pose, vx_mps, vy_mps), sim_ms + 10);
    }

    // server 收到的某一種 payload，照順序
    template <typename Payload>
    std::vector<Payload> received() const {
        std::vector<Payload> found;
        for (const link::BoardMessage& message : to_server) {
            if (const auto* payload = std::get_if<Payload>(&message.payload)) {
                found.push_back(*payload);
            }
        }
        return found;
    }

    // server 收到的 ack 和結果（不含 height、heartbeat），照順序
    std::vector<link::BoardMessage> replies() const {
        std::vector<link::BoardMessage> found;
        for (const link::BoardMessage& message : to_server) {
            if (!std::holds_alternative<link::Height>(message.payload) &&
                !std::holds_alternative<link::Heartbeat>(message.payload)) {
                found.push_back(message);
            }
        }
        return found;
    }

private:
    void send_to_board(const link::Datagram& datagram, std::int64_t ms) {
        const std::optional<link::ServerMessage> message = link::wire::decode_server_message(datagram);
        REQUIRE(message);
        to_board.push_back(*message);
        deliver(board.on_server_datagram(datagram.data(), datagram.size(), at(ms)), ms);
    }

    void deliver(const std::vector<link::Datagram>& datagrams, std::int64_t ms) {
        for (const link::Datagram& datagram : datagrams) {
            link::ServerLink::Received received = server.on_datagram(datagram, Now{});
            REQUIRE(received.message);
            to_server.push_back(*received.message);
            for (const link::Datagram& reply : received.to_board) {
                send_to_board(reply, ms);
            }
        }
    }
};

synthetic::Pose hover_at(double height_m, double north_m, double east_m) {
    synthetic::Pose pose = hover(height_m);
    pose.north_m = north_m;
    pose.east_m = east_m;
    return pose;
}

}  // namespace

TEST_CASE("7.5 m 平地按推薦：先回 ack，再回正下方的推薦點，server 回 ack（manual-tests 2.3、§8.5、§9.1）") {
    Pair pair;
    // 北、東不同：x、y 對調時 north_m、east_m 會錯
    pair.hover(hover_at(7.5, 3.0, -2.0), 1, 1000);

    const std::uint32_t request_id = pair.press_and_tick(pair.server.suggest(Now{}), 1030);

    const std::vector<link::BoardMessage> replies = pair.replies();
    REQUIRE(replies.size() == 2);
    REQUIRE(std::holds_alternative<link::Ack>(replies[0].payload));
    const auto& ack = std::get<link::Ack>(replies[0].payload);
    CHECK(ack.ack_type == link::AckType::suggest_request);
    CHECK(ack.request_id == request_id);
    REQUIRE(std::holds_alternative<link::DropSuggestion>(replies[1].payload));
    const auto& suggestion = std::get<link::DropSuggestion>(replies[1].payload);
    CHECK(suggestion.request_id == request_id);
    CHECK(suggestion.request_session_id == kServerSession);
    CHECK(suggestion.frame_timestamp == std::optional<std::uint64_t>(1000));
    CHECK(suggestion.ok);
    CHECK_FALSE(suggestion.reason);
    CHECK(suggestion.counts.empty());
    REQUIRE(suggestion.point);
    const DropPoint& point = *suggestion.point;
    // 正下方：Z 中心在相機光軸上，投影到 RGB 的主點 (cx, cy) = (320, 240)
    CHECK(point.pixel_u == 320);
    CHECK(point.pixel_v == 240);
    CHECK(std::abs(point.right_m) < kToleranceM);
    CHECK(std::abs(point.forward_m) < kToleranceM);
    CHECK(std::abs(point.north_m - 3.0) < kToleranceM);
    CHECK(std::abs(point.east_m - -2.0) < kToleranceM);
    CHECK(std::abs(point.down_m) < kToleranceM);  // 地面通過 down = 0
    CHECK(std::abs(point.depth_m - 7.5) < kToleranceM);
    REQUIRE(point.height_diff_m);
    CHECK(std::abs(*point.height_diff_m) < kToleranceM);

    // server 收到結果回 ack（§9.1）
    REQUIRE_FALSE(pair.to_board.empty());
    REQUIRE(std::holds_alternative<link::Ack>(pair.to_board.back().payload));
    const auto& server_ack = std::get<link::Ack>(pair.to_board.back().payload);
    CHECK(server_ack.ack_type == link::AckType::drop_suggestion);
    CHECK(server_ack.request_id == request_id);
    CHECK(pair.to_board.back().envelope.session_id == kServerSession);
}

TEST_CASE("請求這次只回 ack，核心在下一個事件才處理：ack 不用等推薦算完（§9.1 馬上回 ack，QA S9）") {
    Pair pair;
    pair.hover(hover(7.5), 1, 1000);

    const std::uint32_t request_id = pair.press(pair.server.suggest(Now{}), 1030);

    const std::vector<link::BoardMessage> acked = pair.replies();
    REQUIRE(acked.size() == 1);
    REQUIRE(std::holds_alternative<link::Ack>(acked[0].payload));
    CHECK(std::get<link::Ack>(acked[0].payload).request_id == request_id);

    pair.tick(1040);

    const std::vector<link::DropSuggestion> results = pair.received<link::DropSuggestion>();
    REQUIRE(results.size() == 1);
    CHECK(results[0].request_id == request_id);
    CHECK(results[0].ok);
}

TEST_CASE("請求之後第一個事件是深度幀：結果跟著那一幀送出") {
    Pair pair;
    const synthetic::Pose pose = hover(7.5);
    pair.hover(pose, 1, 1000);
    pair.press(pair.server.suggest(Now{}), 1030);

    pair.tcp(depth_frame_bytes(pair.config, 2, 1033, pose), 1040);

    CHECK(pair.received<link::DropSuggestion>().size() == 1);
}

TEST_CASE("請求之後第一個事件是 MAVLink：結果跟著那一則送出") {
    Pair pair;
    const synthetic::Pose pose = hover(7.5);
    pair.hover(pose, 1, 1000);
    pair.press(pair.server.suggest(Now{}), 1030);

    pair.mavlink(attitude_bytes(1020, pose), 1040);

    CHECK(pair.received<link::DropSuggestion>().size() == 1);
}

TEST_CASE("排著的請求用收到時的時間交給核心：下一個事件晚到、資料已經過期，推薦照樣用收到時能用的幀（§8.1）") {
    Pair pair;
    pair.hover(hover(7.5), 1, 1000);
    pair.press(pair.server.suggest(Now{}), 1030);

    // 1600 ms 時 PX4 和深度都超過 timing.data_max_age_ms（500 ms）沒來：這時才交給核心的話是 no_depth
    pair.tick(1600);

    const std::vector<link::DropSuggestion> results = pair.received<link::DropSuggestion>();
    REQUIRE(results.size() == 1);
    CHECK(results[0].ok);
}

namespace {

// server 收到的最後一則推薦結果
link::DropSuggestion last_suggestion(const Pair& pair) {
    const std::vector<link::DropSuggestion> found = pair.received<link::DropSuggestion>();
    REQUIRE_FALSE(found.empty());
    return found.back();
}

}  // namespace

TEST_CASE("推薦找不到：沒有位置欄位，counts 四個原因都列，沒出現的是 0（§8.6、§9.2 counts 的慣例）") {
    Pair pair;
    // 12 m 平地：地面超過 suggest.max_distance_m（8 m），每個位置都是 too_high（§8.6 第 4 項）
    pair.hover(hover(12.0), 1, 1000);

    const std::uint32_t request_id = pair.press_and_tick(pair.server.suggest(Now{}), 1030);

    const link::DropSuggestion suggestion = last_suggestion(pair);
    CHECK(suggestion.request_id == request_id);
    CHECK(suggestion.request_session_id == kServerSession);
    CHECK(suggestion.frame_timestamp == std::optional<std::uint64_t>(1000));
    CHECK_FALSE(suggestion.ok);
    CHECK_FALSE(suggestion.point);
    CHECK(name(suggestion.reason) == "too_high");
    REQUIRE(suggestion.counts.size() == 4);
    CHECK(suggestion.counts.at(SuggestReason::too_high) > 0);
    CHECK(suggestion.counts.at(SuggestReason::invalid_depth) == 0);
    CHECK(suggestion.counts.at(SuggestReason::terrain) == 0);
    CHECK(suggestion.counts.at(SuggestReason::excluded) == 0);
}

TEST_CASE("推薦找不到、沒有搜尋（傾斜）：counts 四個原因都是 0（§8.2、§8.6）") {
    Pair pair;
    synthetic::Pose pose = hover(7.5);
    pose.roll = 0.2;  // 約 11.5°，超過 limits.max_tilt_deg（5°）
    pair.hover(pose, 1, 1000);

    pair.press_and_tick(pair.server.suggest(Now{}), 1030);

    const link::DropSuggestion suggestion = last_suggestion(pair);
    CHECK_FALSE(suggestion.ok);
    CHECK(name(suggestion.reason) == "tilted");
    CHECK(suggestion.counts == std::map<SuggestReason, int>{{SuggestReason::too_high, 0},
                                                            {SuggestReason::invalid_depth, 0},
                                                            {SuggestReason::terrain, 0},
                                                            {SuggestReason::excluded, 0}});
}

TEST_CASE("換一個：送 exclude_last，第二個點離第一個點 ≥ 排除半徑（manual-tests 2.4、§8.8）") {
    Pair pair;
    synthetic::Pose pose = hover_at(7.5, 3.0, -2.0);
    // 機頭朝東：Rz(90°)·(forward, right) = (−right, forward)。yaw 沒交給核心的話世界座標會是 (forward, right)
    pose.yaw = kPi / 2;
    pair.hover(pose, 1, 1000);

    pair.press_and_tick(pair.server.suggest(Now{}), 1030);
    const std::uint32_t another = pair.press_and_tick(pair.server.suggest_another(Now{}), 1040);

    const link::ServerMessage& request = pair.to_board.at(pair.to_board.size() - 2);
    REQUIRE(std::holds_alternative<SuggestRequest>(request.payload));
    CHECK(std::get<SuggestRequest>(request.payload).request_id == another);
    CHECK(std::get<SuggestRequest>(request.payload).exclude_last);
    const std::vector<link::DropSuggestion> results = pair.received<link::DropSuggestion>();
    REQUIRE(results.size() == 2);
    REQUIRE(results[0].point);
    REQUIRE(results[1].point);
    CHECK(results[1].request_id == another);
    const DropPoint& first = *results[0].point;
    const DropPoint& second = *results[1].point;
    const double moved_m = std::hypot(second.north_m - first.north_m, second.east_m - first.east_m);
    CHECK(moved_m >= load_config(kConfigPath).suggest.exclude_radius_m);
    CHECK(std::abs(second.north_m - (3.0 - second.right_m)) < kToleranceM);
    CHECK(std::abs(second.east_m - (-2.0 + second.forward_m)) < kToleranceM);
}

namespace {

// 按「確認」之後送 scenes 的每一幀（frame_id 2、3、…，sim time 1100、1200、… ms），回傳 server 收到的確認結果。
// 第 1 幀（sim time 1000 ms）在按之前，不算（§7 用之後收到的幀）
std::vector<link::DropCheck> check_frames(Pair& pair, const synthetic::Pose& pose,
                                          const std::vector<synthetic::Scene>& scenes, float vx_mps = 0,
                                          float vy_mps = 0) {
    pair.hover(pose, 1, 1000, {}, vx_mps, vy_mps);
    pair.press(pair.server.check(Now{}), 1030);
    std::int64_t sim_ms = 1000;
    std::uint32_t frame_id = 1;
    for (const synthetic::Scene& scene : scenes) {
        sim_ms += 100;
        pair.hover(pose, ++frame_id, sim_ms, scene, vx_mps, vy_mps);
    }
    return pair.received<link::DropCheck>();
}

}  // namespace

TEST_CASE("3 m 平地按確認：先回 ack，收滿 10 幀後回合格，server 回 ack（manual-tests 2.5、§7）") {
    Pair pair;
    const std::vector<link::DropCheck> checks =
        check_frames(pair, hover(3.0), std::vector<synthetic::Scene>(10));

    const link::ServerMessage& request = pair.to_board.front();
    REQUIRE(std::holds_alternative<CheckRequest>(request.payload));
    const std::uint32_t request_id = std::get<CheckRequest>(request.payload).request_id;
    const std::vector<link::BoardMessage> replies = pair.replies();
    REQUIRE(replies.size() == 2);
    REQUIRE(std::holds_alternative<link::Ack>(replies[0].payload));
    CHECK(std::get<link::Ack>(replies[0].payload).ack_type == link::AckType::check_request);
    CHECK(std::get<link::Ack>(replies[0].payload).request_id == request_id);
    REQUIRE(checks.size() == 1);
    const link::DropCheck& check = checks[0];
    CHECK(check.request_id == request_id);
    CHECK(check.request_session_id == kServerSession);
    CHECK(check.frame_timestamp == std::optional<std::uint64_t>(2000));  // 第 10 幀
    CHECK(check.ok);
    CHECK_FALSE(check.reason);
    CHECK(check.counts.empty());

    REQUIRE(std::holds_alternative<link::Ack>(pair.to_board.back().payload));
    CHECK(std::get<link::Ack>(pair.to_board.back().payload).ack_type == link::AckType::drop_check);
    CHECK(std::get<link::Ack>(pair.to_board.back().payload).request_id == request_id);
}

namespace {

// Z 中心 0.5 × 0.5 m、深 0.5 m 的坑：比 evaluate.hole_depth_m（0.4 m）深，一幀判 hole（§6.2）
synthetic::Scene centre_hole() {
    synthetic::Scene scene;
    scene.pits.push_back({{-0.25, 0.25, -0.25, 0.25}, 0.5});
    return scene;
}

}  // namespace

TEST_CASE("確認不合格：reason 是最多的原因，counts 只列出現過的（§7、§9.2 counts 的慣例）") {
    Pair pair;
    // 3 幀 hole、7 幀合格：合格 < drop_check.min_pass（8）
    std::vector<synthetic::Scene> scenes(3, centre_hole());
    scenes.resize(10);

    const std::vector<link::DropCheck> checks = check_frames(pair, hover(3.0), scenes);

    REQUIRE(checks.size() == 1);
    CHECK_FALSE(checks[0].ok);
    CHECK(name(checks[0].reason) == "hole");
    CHECK(checks[0].counts == std::map<CheckReason, int>{{CheckReason::hole, 3}});
}

// vx、vy 分開送：LOCAL_POSITION_NED 的速度有交給核心，不是只看其中一個（M2 04 review SP1 延到這裡）
TEST_CASE("確認：PX4 只有往北或只有往東 1 m/s 都是 moving（§7）") {
    for (const bool north : {true, false}) {
        CAPTURE(north);
        Pair pair;
        const std::vector<link::DropCheck> checks = check_frames(pair, hover(3.0), std::vector<synthetic::Scene>(10),
                                                                 north ? 1.0F : 0.0F, north ? 0.0F : 1.0F);

        REQUIRE(checks.size() == 1);
        CHECK(name(checks[0].reason) == "moving");
        CHECK(checks[0].counts == std::map<CheckReason, int>{{CheckReason::moving, 10}});
    }
}

TEST_CASE("server 的請求和 ack：timestamp 沒有值，seq 和 request_id 在 session 內遞增（§9.1）") {
    Pair pair;
    pair.hover(hover(7.5), 1, 1000);

    const std::uint32_t first = pair.press_and_tick(pair.server.suggest(Now{}), 1030);
    const std::uint32_t second = pair.press_and_tick(pair.server.check(Now{}), 1040);
    const std::uint32_t third = pair.press_and_tick(pair.server.suggest_another(Now{}), 1050);

    CHECK(second > first);
    CHECK(third > second);
    REQUIRE(pair.to_board.size() >= 4);  // 三個請求，加上推薦結果的 ack
    for (std::size_t i = 0; i < pair.to_board.size(); ++i) {
        CAPTURE(i);
        CHECK(pair.to_board[i].envelope.session_id == kServerSession);
        CHECK_FALSE(pair.to_board[i].envelope.timestamp_ms);
        if (i > 0) {
            CHECK(pair.to_board[i].envelope.seq > pair.to_board[i - 1].envelope.seq);
        }
    }
}

namespace {

// 暫定編碼的位置（M2 spec「暫定編碼」）：外層是 type u8、session_id u32、seq u32、timestamp（旗標 u8＋u64）
constexpr std::size_t kEnvelopeBytes = 18;
// suggest_request：request_id u32、exclude_last u8
constexpr std::size_t kExcludeLastOffset = kEnvelopeBytes + 4;
// drop_suggestion：request_id u32、request_session_id u32、frame_timestamp 9、ok u8、pixel_u（旗標＋i32）、
// pixel_v（旗標＋i32）、7 個 f32、reason（旗標＋u8）、counts 8 × u32
constexpr std::size_t kSuggestionOkOffset = kEnvelopeBytes + 4 + 4 + 9;
constexpr std::size_t kPixelUFlagOffset = kSuggestionOkOffset + 1;
constexpr std::size_t kSuggestionReasonOffset = kPixelUFlagOffset + 5 + 5 + 7 * 4;
constexpr std::size_t kSuggestionCountsOffset = kSuggestionReasonOffset + 2;
// drop_check：request_id u32、request_session_id u32、frame_timestamp 9、ok u8、reason（旗標＋u8）、counts 10 × u32
constexpr std::size_t kCheckReasonOffset = kEnvelopeBytes + 4 + 4 + 9 + 1;

link::Datagram with_byte(link::Datagram bytes, std::size_t offset, std::uint8_t value) {
    bytes.at(offset) = value;
    return bytes;
}

// 開發板端 link 直接收 datagram，回傳它要送給 server 的
std::vector<link::Datagram> board_receives(link::BoardLink& board, const link::Datagram& datagram) {
    return board.on_server_datagram(datagram.data(), datagram.size(), at(1030));
}

}  // namespace

TEST_CASE("開發板收到解不出來的請求：不回 ack，也不交給核心（§9.1、C-1）") {
    const Config config = load_config(kConfigPath);
    link::BoardLink board(config, kBoardSession);
    link::ServerLink server(kServerSession);
    const link::Datagram suggest = server.suggest(Now{}).datagram;
    link::Datagram longer = suggest;
    longer.push_back(0);
    link::Datagram shorter = suggest;
    shorter.pop_back();

    CHECK(board_receives(board, {}).empty());
    CHECK(board_receives(board, longer).empty());
    CHECK(board_receives(board, shorter).empty());
    CHECK(board_receives(board, with_byte(suggest, 0, 99)).empty());  // 不認得的訊息種類
    // 開發板送的種類（height）不是 server 會送的
    CHECK(board_receives(board, board.on_tick(at(0)).front()).empty());
    CHECK(board_receives(board, with_byte(suggest, kExcludeLastOffset, 2)).empty());  // bool 只能是 0、1
    // 同一個請求沒壞的話有 ack
    CHECK(board_receives(board, suggest).size() >= 1);
}

namespace {

// 找到的推薦結果，位置欄位都有值
link::DropSuggestion found_suggestion() {
    DropPoint point{};
    point.pixel_u = -5;  // 負的：i32 的二補數要讀回負數
    point.pixel_v = 7;
    point.forward_m = 1.25;
    point.right_m = -0.5;
    point.north_m = 31.75;
    point.east_m = -12.5;
    point.down_m = -0.25;
    point.depth_m = 7.0;
    point.height_diff_m = 0.5;
    return {13, kServerSession, 123300, true, point, std::nullopt, {}};
}

link::Datagram board_datagram(link::BoardMessage::Payload payload) {
    return link::wire::encode(link::BoardMessage{{kBoardSession, 7, 123456}, std::move(payload)});
}

std::optional<link::BoardMessage> server_receives(const link::Datagram& datagram) {
    return link::ServerLink(kServerSession).on_datagram(datagram, Now{}).message;
}

}  // namespace

TEST_CASE("推薦結果編碼再解開：位置欄位照原樣（f32 能精確表示的值），pixel 可以是負的（M2 spec「暫定編碼」）") {
    const std::optional<link::BoardMessage> message = server_receives(board_datagram(found_suggestion()));

    REQUIRE(message);
    REQUIRE(std::holds_alternative<link::DropSuggestion>(message->payload));
    const auto& suggestion = std::get<link::DropSuggestion>(message->payload);
    CHECK(suggestion.frame_timestamp == std::optional<std::uint64_t>(123300));
    REQUIRE(suggestion.point);
    CHECK(suggestion.point->pixel_u == -5);
    CHECK(suggestion.point->pixel_v == 7);
    CHECK(suggestion.point->forward_m == 1.25);
    CHECK(suggestion.point->right_m == -0.5);
    CHECK(suggestion.point->north_m == 31.75);
    CHECK(suggestion.point->east_m == -12.5);
    CHECK(suggestion.point->down_m == -0.25);
    CHECK(suggestion.point->depth_m == 7.0);
    CHECK(suggestion.point->height_diff_m == std::optional<double>(0.5));
}

TEST_CASE("推薦點的 height_diff_m 沒有值時照樣是沒有值（§9.2 可能是 null 的欄位）") {
    link::DropSuggestion suggestion = found_suggestion();
    suggestion.point->height_diff_m.reset();

    const std::optional<link::BoardMessage> message = server_receives(board_datagram(suggestion));

    REQUIRE(message);
    const auto& decoded = std::get<link::DropSuggestion>(message->payload);
    REQUIRE(decoded.point);
    CHECK_FALSE(decoded.point->height_diff_m);
}

TEST_CASE("server 收到解不出來的結果：沒有訊息，也不回 ack（C-1）") {
    const link::Datagram suggestion = board_datagram(found_suggestion());
    const link::Datagram check = board_datagram(link::DropCheck{15, kServerSession, 130400, false, CheckReason::hole,
                                                                {{CheckReason::hole, 6}}});
    REQUIRE(server_receives(suggestion));
    REQUIRE(server_receives(check));

    SUBCASE("ok 是 0、1 以外的值") { CHECK_FALSE(server_receives(with_byte(suggestion, kSuggestionOkOffset, 2))); }
    SUBCASE("找到了卻沒有 pixel") { CHECK_FALSE(server_receives(with_byte(suggestion, kPixelUFlagOffset, 0))); }
    SUBCASE("「沒有值」的旗標不是 0、1") {
        CHECK_FALSE(server_receives(with_byte(suggestion, kPixelUFlagOffset, 2)));
    }
    SUBCASE("推薦的 reason 代碼不認得") {
        link::Datagram bytes = with_byte(suggestion, kSuggestionReasonOffset, 1);
        CHECK_FALSE(server_receives(with_byte(bytes, kSuggestionReasonOffset + 1, 8)));  // 代碼 0～7
    }
    SUBCASE("確認的 reason 代碼不認得") {
        CHECK_FALSE(server_receives(with_byte(check, kCheckReasonOffset + 1, 10)));  // 代碼 0～9
    }
    SUBCASE("不回 ack") {
        CHECK(link::ServerLink(kServerSession).on_datagram(with_byte(check, kCheckReasonOffset + 1, 10), Now{}).to_board.empty());
    }
}

TEST_CASE("counts 的一格超過 int 時當成 int 的上限，不會變成負的") {
    link::DropSuggestion suggestion = found_suggestion();
    suggestion.ok = false;
    suggestion.point.reset();
    suggestion.reason = SuggestReason::terrain;
    link::Datagram bytes = board_datagram(suggestion);
    // terrain 的代碼是 6（SuggestReason 的宣告順序），一格 4 bytes
    for (std::size_t i = 0; i < 4; ++i) {
        bytes.at(kSuggestionCountsOffset + 6 * 4 + i) = 0xff;
    }

    const std::optional<link::BoardMessage> message = server_receives(bytes);

    REQUIRE(message);
    CHECK(std::get<link::DropSuggestion>(message->payload).counts.at(SuggestReason::terrain) == INT32_MAX);
}

TEST_CASE("server 收到 ack_type 代碼不認得的 ack：解不出來（C-1）") {
    // ack：外層之後是 ack_type u8，代碼 0～3（AckType 的宣告順序）
    const link::Datagram ack = board_datagram(link::Ack{link::AckType::check_request, 15});
    REQUIRE(server_receives(ack));

    CHECK_FALSE(server_receives(with_byte(ack, kEnvelopeBytes, 4)));
}

TEST_CASE("同一個推薦請求在下一個事件前到兩次：只有一個結果，程式不會終止（§9.1 去重，B-3，review S1／SP1，M2 06）") {
    Pair pair;
    pair.hover(hover(7.5), 1, 1000);
    const link::ServerLink::Request request = pair.server.suggest(Now{});

    // UDP 重複送達：同一個 datagram 到兩次。第二次是重複的（M2 06），只回 ack，不再交給核心
    pair.press(request, 1030);
    pair.press(request, 1031);
    pair.tick(1040);

    const std::vector<link::DropSuggestion> results = pair.received<link::DropSuggestion>();
    REQUIRE(results.size() == 1);
    CHECK(results[0].request_id == request.request_id);
    CHECK(results[0].request_session_id == kServerSession);
}

TEST_CASE("server 重啟後用到同一個 request_id：核心不理新的確認，舊的結果帶舊的 session（§12，review A1）") {
    Pair pair;
    pair.hover(hover(3.0), 1, 1000);
    const std::uint32_t old_id = pair.press(pair.server.check(Now{}), 1030);
    // 收幀途中 server 重啟：新的 session，request_id 從頭開始，剛好跟等待中的一樣
    link::ServerLink restarted(kServerSession + 1);
    const link::ServerLink::Request again = restarted.check(Now{});
    REQUIRE(again.request_id == old_id);
    std::int64_t sim_ms = 1000;
    for (std::uint32_t frame_id = 2; frame_id <= 11; ++frame_id) {
        sim_ms += 100;
        if (frame_id == 4) {
            pair.press(again, sim_ms - 50);
        }
        pair.hover(hover(3.0), frame_id, sim_ms);
    }

    // 核心把新的確認當成重送不理（decision_core.h），收滿的是舊的那個：結果要帶舊的 session，
    // 重啟後的 server 才會丟掉它（§9.1 request_session_id、§12）
    const std::vector<link::DropCheck> checks = pair.received<link::DropCheck>();
    REQUIRE(checks.size() == 1);
    CHECK(checks[0].request_session_id == kServerSession);
}

TEST_CASE("等待中的確認已經該回時收到新的確認：每個結果帶自己的 session（§12，review A1）") {
    Pair pair;
    pair.hover(hover(3.0), 1, 1000);
    const std::uint32_t old_id = pair.press(pair.server.check(Now{}), 1030);
    pair.tick(1040);
    // server 重啟，request_id 剛好跟等待中的一樣。到的時候舊的已經過期（data_max_age_ms 500）：
    // 核心先回舊的，再接受新的（decision_core.h），新的也過期，下一個事件回
    link::ServerLink restarted(kServerSession + 1);
    const link::ServerLink::Request again = restarted.check(Now{});
    REQUIRE(again.request_id == old_id);
    pair.press(again, 1700);
    // 又重啟一次：新的那個還在等，這個到的時候它也已經過期，核心先回它，再接受這一個
    link::ServerLink restarted_again(kServerSession + 2);
    pair.press(restarted_again.check(Now{}), 1701);
    pair.tick(1710);

    const std::vector<link::DropCheck> checks = pair.received<link::DropCheck>();
    REQUIRE(checks.size() == 3);
    CHECK(checks[0].request_session_id == kServerSession);
    CHECK(checks[1].request_session_id == kServerSession + 1);
    CHECK(checks[2].request_session_id == kServerSession + 2);
}

TEST_CASE("沒有等待中的確認時，request_id 跟回過的一樣也是新的請求：結果帶新的 session（§12，review A1）") {
    Pair pair;
    pair.hover(hover(3.0), 1, 1000);
    const std::uint32_t old_id = pair.press(pair.server.check(Now{}), 1030);
    std::int64_t sim_ms = 1000;
    for (std::uint32_t frame_id = 2; frame_id <= 11; ++frame_id) {
        sim_ms += 100;
        pair.hover(hover(3.0), frame_id, sim_ms);
    }
    REQUIRE(pair.received<link::DropCheck>().size() == 1);
    // 回過之後 server 重啟，同一個 request_id；資料已經過期，核心馬上回 no_depth
    link::ServerLink restarted(kServerSession + 1);
    const link::ServerLink::Request again = restarted.check(Now{});
    REQUIRE(again.request_id == old_id);
    pair.press(again, sim_ms + 700);
    pair.tick(sim_ms + 710);

    const std::vector<link::DropCheck> checks = pair.received<link::DropCheck>();
    REQUIRE(checks.size() == 2);
    CHECK(checks[1].request_session_id == kServerSession + 1);
}

TEST_CASE("等待中的確認被更大的 request_id 取代：結果帶新的 session（§9.1 request_session_id）") {
    Pair pair;
    pair.hover(hover(3.0), 1, 1000);
    pair.press(pair.server.check(Now{}), 1030);
    // 重啟後的 server 先送過一個推薦，確認的 request_id 比等待中的大，取代它
    link::ServerLink restarted(kServerSession + 1);
    restarted.suggest(Now{});
    pair.press(restarted.check(Now{}), 1040);
    pair.tick(1700);

    const std::vector<link::DropCheck> checks = pair.received<link::DropCheck>();
    REQUIRE(checks.size() == 1);
    CHECK(checks[0].request_id == 1);
    CHECK(checks[0].request_session_id == kServerSession + 1);
}

TEST_CASE("等待中的確認在新的請求交給核心的同一刻收滿：先回它，新的確認照樣收，不會只回 ack（§9.1，review R2-A1）") {
    Pair pair;
    pair.hover(hover(3.0), 1, 1000);
    const std::uint32_t old_id = pair.press(pair.server.check(Now{}), 1030);
    std::int64_t sim_ms = 1000;
    for (std::uint32_t frame_id = 2; frame_id <= 10; ++frame_id) {
        sim_ms += 100;
        pair.hover(hover(3.0), frame_id, sim_ms);
    }
    REQUIRE(pair.received<link::DropCheck>().empty());
    // 第 11 幀只有前一筆 PX4：等內插（timing.interpolation_max_ms 100），2100 之後才收進確認
    pair.mavlink(attitude_bytes(1990, hover(3.0)), 1990);
    pair.mavlink(position_bytes(1990, hover(3.0), 0, 0), 1990);
    pair.tcp(depth_frame_bytes(pair.config, 11, 2000, hover(3.0), {}), 2000);
    REQUIRE(pair.received<link::DropCheck>().empty());
    // server 重啟，同一個 request_id，到的時候第 11 幀的等待已經到期：舊的確認收滿 10 幀先回，
    // 新的不是重送（等待中的已經回了），要照樣收幀、回結果
    link::ServerLink restarted(kServerSession + 1);
    const link::ServerLink::Request again = restarted.check(Now{});
    REQUIRE(again.request_id == old_id);
    pair.press(again, 2105);
    pair.tick(2106);
    REQUIRE(pair.received<link::DropCheck>().size() == 1);
    sim_ms = 2100;
    for (std::uint32_t frame_id = 12; frame_id <= 21; ++frame_id) {
        sim_ms += 100;
        pair.hover(hover(3.0), frame_id, sim_ms);
    }

    const std::vector<link::DropCheck> checks = pair.received<link::DropCheck>();
    REQUIRE(checks.size() == 2);
    CHECK(checks[0].request_session_id == kServerSession);
    CHECK(checks[1].ok);
    CHECK(checks[1].request_session_id == kServerSession + 1);
}

TEST_CASE("server 重啟後推薦的 request_id 比較小：結果帶新的 session（§9.1 request_session_id、§12，review R2-S1）") {
    Pair pair;
    pair.hover(hover(7.5), 1, 1000);
    pair.press_and_tick(pair.server.suggest(Now{}), 1030);
    pair.press_and_tick(pair.server.suggest(Now{}), 1060);
    // 重啟後的 server 從 0 開始：新的推薦一定取代舊的、重送的也重算（decision_core.h），不看 request_id 大小
    link::ServerLink restarted(kServerSession + 1);
    const link::ServerLink::Request again = restarted.suggest(Now{});
    REQUIRE(again.request_id == 0);
    pair.press_and_tick(again, 1090);

    const std::vector<link::DropSuggestion> results = pair.received<link::DropSuggestion>();
    REQUIRE(results.size() == 3);
    CHECK(results[2].request_id == 0);
    CHECK(results[2].request_session_id == kServerSession + 1);
}
