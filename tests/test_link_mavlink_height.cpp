#include <doctest/doctest.h>
#include <mavlink/common/mavlink.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <variant>
#include <vector>

#include "core/config.h"
#include "link/board_link.h"
#include "link/depth_tcp.h"
#include "link/server_link.h"
#include "synthetic/synthetic_depth.h"
#include "test_support.h"

// MAVLink 進來、height 出去：開發板端 link 收 ATTITUDE、LOCAL_POSITION_NED，核心回的高度送給 server
// （dev_board_spec.md §4、§9.2，M2 04）
using namespace dev_board;
using namespace test_support;

namespace {

constexpr const char* kConfigPath = "config/dev_board.json";
constexpr std::uint32_t kSessionId = 0x12345678;
// PX4 的 system、component id（MAVLink 的 autopilot）。開發板不看它們
constexpr std::uint8_t kPx4System = 1;
constexpr std::uint8_t kPx4Component = 1;

// agl 的容許誤差。合成平地的真值是已知的，誤差只來自深度降採樣成整數公釐、和 height 的 agl 是 f32
// （3 m 時約 1e-7 m），都比 5 mm 小得多（B-6）
constexpr double kAglToleranceM = 0.005;

using Bytes = std::vector<std::uint8_t>;

Now at(std::int64_t ms) { return Now{} + std::chrono::milliseconds(ms); }

Bytes to_bytes(const mavlink_message_t& message) {
    Bytes bytes(MAVLINK_MAX_PACKET_LEN);
    bytes.resize(mavlink_msg_to_send_buffer(bytes.data(), &message));
    return bytes;
}

// c_library_v2 編出的 MAVLink datagram（M2 spec Testing Decisions）
Bytes attitude_bytes(std::uint32_t time_boot_ms, const synthetic::Pose& pose) {
    mavlink_message_t message{};
    mavlink_msg_attitude_pack(kPx4System, kPx4Component, &message, time_boot_ms, static_cast<float>(pose.roll),
                              static_cast<float>(pose.pitch), static_cast<float>(pose.yaw), 0, 0, 0);
    return to_bytes(message);
}

// vx、vy 是 north、east 方向的速度（公尺/秒）
Bytes position_bytes(std::uint32_t time_boot_ms, const synthetic::Pose& pose, float vx_mps = 0, float vy_mps = 0) {
    mavlink_message_t message{};
    mavlink_msg_local_position_ned_pack(kPx4System, kPx4Component, &message, time_boot_ms,
                                        static_cast<float>(pose.north_m), static_cast<float>(pose.east_m),
                                        static_cast<float>(pose.down_m), vx_mps, vy_mps, 0);
    return to_bytes(message);
}

// pose 看到的合成深度包成 TCP 幀
Bytes frame_bytes(std::uint32_t frame_id, std::uint64_t timestamp_ms, const synthetic::Pose& pose,
                  const Config& config = load_config(kConfigPath), const synthetic::Scene& scene = {}) {
    const Intrinsics& k = config.camera.depth;
    return link::encode_depth_frame(
        DepthFrame{frame_id, timestamp_ms, k.width, k.height, synthetic::synthesize_depth(scene, config.camera, pose)});
}

Bytes concat(const std::vector<Bytes>& parts) {
    Bytes joined;
    for (const Bytes& part : parts) {
        joined.insert(joined.end(), part.begin(), part.end());
    }
    return joined;
}

// 開發板端 link 送出的每一則，用 server 端 link 解開
class Sent {
public:
    void add(const std::vector<link::Datagram>& datagrams) {
        for (const link::Datagram& datagram : datagrams) {
            const std::optional<link::BoardMessage> message = server_.on_datagram(datagram);
            REQUIRE(message);
            messages_.push_back(*message);
        }
    }

    std::vector<link::BoardMessage> all() const { return messages_; }
    std::vector<link::Height> heights() const { return payloads<link::Height>(); }
    std::vector<link::Heartbeat> heartbeats() const { return payloads<link::Heartbeat>(); }

private:
    template <typename Payload>
    std::vector<Payload> payloads() const {
        std::vector<Payload> found;
        for (const link::BoardMessage& message : messages_) {
            if (const auto* payload = std::get_if<Payload>(&message.payload)) {
                found.push_back(*payload);
            }
        }
        return found;
    }

    link::ServerLink server_;
    std::vector<link::BoardMessage> messages_;
};

// 開發板端 link 和它送出的訊息
struct Board {
    explicit Board(const Config& board_config = load_config(kConfigPath))
        : config(board_config), link(board_config, kSessionId) {}

    Config config;
    link::BoardLink link;
    Sent sent;

    void mavlink(const Bytes& bytes, std::int64_t ms) { sent.add(link.on_mavlink(bytes.data(), bytes.size(), at(ms))); }
    void tcp(const Bytes& bytes, std::int64_t ms) {
        sent.add(link.on_tcp_bytes(bytes.data(), bytes.size(), at(ms)).to_server);
    }
    void tick(std::int64_t ms) { sent.add(link.on_tick(at(ms))); }

    // 姿態、位置在 sim time 990 和 1010 ms 夾住 1000 ms 的深度幀，跟 PX4 一樣先到的先送
    void hover_once(const synthetic::Pose& pose, const synthetic::Scene& scene = {}) {
        mavlink(attitude_bytes(990, pose), 0);
        mavlink(position_bytes(990, pose), 0);
        tcp(frame_bytes(1, 1000, pose, config, scene), 10);
        mavlink(attitude_bytes(1010, pose), 20);
        mavlink(position_bytes(1010, pose), 20);
        tick(20);
    }
};

}  // namespace

TEST_CASE("平地 3 m：姿態、位置夾住深度幀時送出 agl ≈ 3.0 的 height（manual-tests 2.2、§6.1）") {
    Board board;

    board.hover_once(hover(3.0));

    const std::vector<link::Height> heights = board.sent.heights();
    REQUIRE(heights.size() == 1);
    REQUIRE(heights[0].agl);
    CHECK(std::abs(*heights[0].agl - 3.0) < kAglToleranceM);
}

TEST_CASE("平地 3 m：深度和 PX4 都收到時 heartbeat 的 state 是 ok（manual-tests 2.2、§9.2）") {
    Board board;

    board.hover_once(hover(3.0));

    const std::vector<link::Heartbeat> heartbeats = board.sent.heartbeats();
    REQUIRE(heartbeats.size() == 1);
    CHECK(name(heartbeats[0].state) == "ok");
}

TEST_CASE("資料不能用時，每次時間前進都送一則 agl 沒有值的 height（M2 spec「height」、§9.2 agl 可能是 null）") {
    Board board;

    board.tick(0);
    board.tick(50);

    const std::vector<link::Height> heights = board.sent.heights();
    REQUIRE(heights.size() == 2);
    CHECK_FALSE(heights[0].agl);
    CHECK_FALSE(heights[1].agl);
}

TEST_CASE("只收到 PX4 時，外層的 timestamp 是最後收到的 PX4 訊息的時間（§9.1 最後已知的 sim time 也來自 PX4）") {
    Board board;

    board.mavlink(attitude_bytes(7000, hover(3.0)), 0);
    board.tick(0);
    board.mavlink(position_bytes(7020, hover(3.0)), 10);
    board.tick(10);

    const std::vector<link::BoardMessage> sent = board.sent.all();
    REQUIRE(sent.size() == 3);  // 第 0 ms：height（沒有值）、heartbeat；第 10 ms：height（沒有值）
    CHECK(sent[0].envelope.timestamp_ms == std::optional<std::uint64_t>(7000));
    CHECK(sent[1].envelope.timestamp_ms == std::optional<std::uint64_t>(7000));
    CHECK(sent[2].envelope.timestamp_ms == std::optional<std::uint64_t>(7020));
}

TEST_CASE("量不到高度時照送 height，agl 沒有值（§9.2 agl 可能是 null）") {
    Board board;

    // 離地 25 m 超過 far_m 20 m，正下方沒有點（§6.1）
    board.hover_once(hover(25.0));

    const std::vector<link::Height> heights = board.sent.heights();
    REQUIRE(heights.size() == 1);
    CHECK_FALSE(heights[0].agl);
    REQUIRE(board.sent.heartbeats().size() == 1);
    CHECK(name(board.sent.heartbeats()[0].state) == "ok");
}

namespace {

// 開發板不用的 MAVLink 訊息，內容故意跟 hover(3.0) 不同：被當成姿態或位置的話結果會變
std::vector<Bytes> other_mavlink(std::uint32_t time_boot_ms) {
    std::vector<Bytes> others;
    mavlink_message_t message{};
    mavlink_msg_heartbeat_pack(kPx4System, kPx4Component, &message, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_PX4, 0, 0, 0);
    others.push_back(to_bytes(message));
    mavlink_msg_attitude_quaternion_pack(kPx4System, kPx4Component, &message, time_boot_ms, 0.7f, 0.7f, 0, 0, 0, 0,
                                         0, nullptr);
    others.push_back(to_bytes(message));
    mavlink_msg_local_position_ned_cov_pack(kPx4System, kPx4Component, &message, time_boot_ms * 1000ULL, 0, 5.0f,
                                            5.0f, -20.0f, 1.0f, 1.0f, 0, 0, 0, 0, nullptr);
    others.push_back(to_bytes(message));
    mavlink_msg_global_position_int_pack(kPx4System, kPx4Component, &message, time_boot_ms, 0, 0, 20000, 20000, 0,
                                         0, 0, 0);
    others.push_back(to_bytes(message));
    return others;
}

}  // namespace

TEST_CASE("不認得的 MAVLink 訊息不影響結果：agl 照樣 ≈ 3.0、state ok（M2 04）") {
    Board board;
    const synthetic::Pose pose = hover(3.0);

    for (const Bytes& other : other_mavlink(980)) {
        board.mavlink(other, 0);
    }
    board.mavlink(attitude_bytes(990, pose), 0);
    board.mavlink(position_bytes(990, pose), 0);
    board.tcp(frame_bytes(1, 1000, pose), 10);
    for (const Bytes& other : other_mavlink(1005)) {
        board.mavlink(other, 15);
    }
    board.mavlink(attitude_bytes(1010, pose), 20);
    board.mavlink(position_bytes(1010, pose), 20);
    board.tick(20);

    const std::vector<link::Height> heights = board.sent.heights();
    REQUIRE(heights.size() == 1);
    REQUIRE(heights[0].agl);
    CHECK(std::abs(*heights[0].agl - 3.0) < kAglToleranceM);
    CHECK(name(board.sent.heartbeats().at(0).state) == "ok");
}

TEST_CASE("只收到不認得的 MAVLink 訊息時不算收到 PX4：state 是 no_px4（§5 資料過期）") {
    Board board;
    const synthetic::Pose pose = hover(3.0);

    for (const Bytes& other : other_mavlink(990)) {
        board.mavlink(other, 0);
    }
    board.tcp(frame_bytes(1, 1000, pose), 10);
    for (const Bytes& other : other_mavlink(1010)) {
        board.mavlink(other, 20);
    }
    board.tick(20);

    REQUIRE(board.sent.heartbeats().size() == 1);
    CHECK(name(board.sent.heartbeats()[0].state) == "no_px4");
}

// 相機裝在機身中心前面或右邊 1 m，相機正下方是 1 m 深的坑，機身中心正下方的 Z 是平地（同 test_height）。
// 相機跟著機身傾斜升降：姿態沒轉進核心、或 roll 和 pitch 對調，agl 都會差 4 cm 以上
TEST_CASE("ATTITUDE 的 roll、pitch 照原樣交給核心：傾斜時 agl 是相機的垂直高度（§6.1）") {
    const double degree = std::acos(-1.0) / 180.0;
    Config config = load_config(kConfigPath);
    synthetic::Scene scene;
    synthetic::Pose pose = hover(3.0);
    double camera_height_m = 0.0;
    SUBCASE("相機在前面，機頭朝下 5°：低 sin(5°)") {
        config.camera.t_cam = {1.0, 0.0, 0.0};
        scene.pits = {{{0.75, 5.0, -5.0, 5.0}, 1.0}};
        pose.roll = 2.0 * degree;
        pose.pitch = -5.0 * degree;
        camera_height_m = 3.0 + std::sin(pose.pitch);
    }
    SUBCASE("相機在右邊，右翼抬起 5°：高 sin(5°)·cos(pitch)") {
        config.camera.t_cam = {0.0, 1.0, 0.0};
        scene.pits = {{{-5.0, 5.0, 0.75, 5.0}, 1.0}};
        pose.roll = -5.0 * degree;
        pose.pitch = 2.0 * degree;
        camera_height_m = 3.0 - std::sin(pose.roll) * std::cos(pose.pitch);
    }
    Board board(config);

    board.hover_once(pose, scene);

    const std::vector<link::Height> heights = board.sent.heights();
    REQUIRE(heights.size() == 1);
    REQUIRE(heights[0].agl);
    CHECK(std::abs(*heights[0].agl - camera_height_m) < kAglToleranceM);
}

TEST_CASE("一個 datagram 裡有好幾則 MAVLink 訊息時每則都收（PX4 會把幾則湊成一個 UDP 封包）") {
    Board board;
    const synthetic::Pose pose = hover(3.0);
    const std::vector<Bytes> others = other_mavlink(1000);

    board.mavlink(concat({attitude_bytes(990, pose), others[0], position_bytes(990, pose)}), 0);
    board.tcp(frame_bytes(1, 1000, pose), 10);
    board.mavlink(concat({others[1], attitude_bytes(1010, pose), position_bytes(1010, pose), others[2]}), 20);
    board.tick(20);

    const std::vector<link::Height> heights = board.sent.heights();
    REQUIRE(heights.size() == 1);
    REQUIRE(heights[0].agl);
    CHECK(std::abs(*heights[0].agl - 3.0) < kAglToleranceM);
}

// M2 04 送出的只有 height、heartbeat，速度只有這裡看得到：核心收到不是有限值的速度時整筆位置不收
// （decision_core.h on_position，M1）。速度沒交給核心（或填成 0）時位置會被收下，state 變成 ok。
// vx、vy 對調要等 M2 05 drop_check 的 moving（§7）才看得到（M2 04 review SP1）
TEST_CASE("LOCAL_POSITION_NED 的 vx、vy 交給核心：不是有限值時整筆位置不收，state 是 no_px4") {
    Board board;
    const synthetic::Pose pose = hover(3.0);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    float vx_mps = 0;
    float vy_mps = 0;
    SUBCASE("vx 是 NaN") { vx_mps = nan; }
    SUBCASE("vy 是 NaN") { vy_mps = nan; }

    board.mavlink(attitude_bytes(990, pose), 0);
    board.mavlink(position_bytes(990, pose, vx_mps, vy_mps), 0);
    board.tcp(frame_bytes(1, 1000, pose), 10);
    board.mavlink(attitude_bytes(1010, pose), 20);
    board.mavlink(position_bytes(1010, pose, vx_mps, vy_mps), 20);
    board.tick(20);

    REQUIRE(board.sent.heartbeats().size() == 1);
    CHECK(name(board.sent.heartbeats()[0].state) == "no_px4");
}

TEST_CASE("CRC 錯的 MAVLink 訊息不收（網路的資料，C-1）") {
    Board board;
    const synthetic::Pose pose = hover(3.0);
    Bytes bad_crc = attitude_bytes(990, pose);
    bad_crc.back() ^= 0xFF;

    board.mavlink(bad_crc, 0);
    board.mavlink(position_bytes(990, pose), 0);
    board.tcp(frame_bytes(1, 1000, pose), 10);
    board.tick(10);

    // 位置收到了、姿態沒有：PX4 還是不能用
    REQUIRE(board.sent.heartbeats().size() == 1);
    CHECK(name(board.sent.heartbeats()[0].state) == "no_px4");
}

TEST_CASE("切成兩個 datagram 的 MAVLink 訊息不收：每個 datagram 從頭解析，前一個切到一半的不接上來") {
    Board board;
    const synthetic::Pose pose = hover(3.0);
    const Bytes attitude = attitude_bytes(990, pose);
    const Bytes front(attitude.begin(), attitude.begin() + 10);
    const Bytes back(attitude.begin() + 10, attitude.end());

    board.mavlink(front, 0);
    board.mavlink(back, 0);
    board.mavlink({}, 0);
    board.mavlink(position_bytes(990, pose), 0);
    board.tcp(frame_bytes(1, 1000, pose), 10);
    board.tick(10);

    REQUIRE(board.sent.heartbeats().size() == 1);
    CHECK(name(board.sent.heartbeats()[0].state) == "no_px4");
}

TEST_CASE("PX4 先夾住了，深度幀一到就算：height 跟著這次收到的 TCP 位元組送出（M2 spec「height」）") {
    Board board;
    const synthetic::Pose pose = hover(3.0);
    board.mavlink(attitude_bytes(990, pose), 0);
    board.mavlink(position_bytes(990, pose), 0);
    board.mavlink(attitude_bytes(1010, pose), 5);
    board.mavlink(position_bytes(1010, pose), 5);

    const Bytes frame = frame_bytes(1, 1000, pose);
    const link::TcpOutcome outcome = board.link.on_tcp_bytes(frame.data(), frame.size(), at(10));

    Sent sent;
    sent.add(outcome.to_server);
    const std::vector<link::Height> heights = sent.heights();
    REQUIRE(heights.size() == 1);
    REQUIRE(heights[0].agl);
    CHECK(std::abs(*heights[0].agl - 3.0) < kAglToleranceM);
}

TEST_CASE("沒有值的 height 的位元組照暫定編碼表：22 bytes、agl 填 NaN（M2 spec「暫定編碼」）") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);

    // 沒有資料：時間前進送一則沒有值的 height，再一則 heartbeat
    const std::vector<link::Datagram> sent = board.on_tick(at(0));

    REQUIRE(sent.size() == 2);
    const link::Datagram& bytes = sent[0];
    // type u8＋session_id u32＋seq u32＋timestamp（旗標 u8＋u64）＋agl f32 = 1+4+4+9+4
    REQUIRE(bytes.size() == 22);
    CHECK(bytes[0] == 4);  // height：§9.2 表格第 4 種
    CHECK(bytes[1] == 0x78);  // session_id 0x12345678，低位元組在前
    CHECK(bytes[4] == 0x12);
    CHECK(bytes[9] == 0);  // timestamp 沒有值
    // f32 little-endian：NaN 是指數全 1（0x7F8 那 9 個位元）、尾數不是 0
    const std::uint32_t bits = static_cast<std::uint32_t>(bytes[18]) | static_cast<std::uint32_t>(bytes[19]) << 8 |
                               static_cast<std::uint32_t>(bytes[20]) << 16 | static_cast<std::uint32_t>(bytes[21]) << 24;
    CHECK((bits & 0x7F800000U) == 0x7F800000U);
    CHECK((bits & 0x007FFFFFU) != 0);
}

namespace {

// 照暫定編碼表手寫的 height：session_id 0x0A0B0C0D、seq 0x01020304、timestamp 123123 = 0x01E0F3、agl 3.0f = 0x40400000
link::Datagram height_bytes() {
    return {4, 0x0D, 0x0C, 0x0B, 0x0A, 0x04, 0x03, 0x02, 0x01, 1, 0xF3, 0xE0, 0x01, 0, 0, 0, 0, 0, 0, 0, 0x40, 0x40};
}

}  // namespace

TEST_CASE("server 端解得出照暫定編碼表手寫的 height") {
    const std::optional<link::BoardMessage> message = link::ServerLink{}.on_datagram(height_bytes());

    REQUIRE(message);
    CHECK(message->envelope.session_id == 0x0A0B0C0D);
    CHECK(message->envelope.seq == 0x01020304);
    CHECK(message->envelope.timestamp_ms == std::optional<std::uint64_t>(123123));
    REQUIRE(std::holds_alternative<link::Height>(message->payload));
    CHECK(std::get<link::Height>(message->payload).agl == std::optional<double>(3.0));
}

TEST_CASE("agl 是 NaN 的 height 解成沒有值") {
    link::Datagram bytes = height_bytes();
    bytes[18] = 0x00;  // 0x7FC00000：quiet NaN
    bytes[19] = 0x00;
    bytes[20] = 0xC0;
    bytes[21] = 0x7F;

    const std::optional<link::BoardMessage> message = link::ServerLink{}.on_datagram(bytes);

    REQUIRE(message);
    CHECK_FALSE(std::get<link::Height>(message->payload).agl);
}

TEST_CASE("長度不對的 height 解不出來") {
    link::Datagram shorter = height_bytes();
    shorter.pop_back();
    link::Datagram longer = height_bytes();
    longer.push_back(0);

    CHECK_FALSE(link::ServerLink{}.on_datagram(shorter));
    CHECK_FALSE(link::ServerLink{}.on_datagram(longer));
}
