#include <doctest/doctest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <variant>
#include <vector>

#include "core/config.h"
#include "link/board_link.h"
#include "link/depth_tcp.h"
#include "link/server_link.h"
#include "synthetic/synthetic_depth.h"
#include "link_test_support.h"
#include "test_support.h"

// 深度幀從 TCP 進來：開發板端 link 切幀、只把最新一幀交給核心、heartbeat 的 fps 和 state
// （dev_board_spec.md §4、§9.2，M2 03）
using namespace dev_board;
using namespace test_support;

namespace {

constexpr const char* kConfigPath = "config/dev_board.json";
constexpr std::uint32_t kSessionId = 0x12345678;

using Bytes = std::vector<std::uint8_t>;

Now at(std::int64_t ms) { return Now{} + std::chrono::milliseconds(ms); }

// 時間前進一次，取這次送出的 heartbeat（測試會在 heartbeat 該送的時間呼叫）
link::Heartbeat heartbeat_at(link::BoardLink& board, std::int64_t ms,
                             std::optional<std::uint64_t>* timestamp_ms = nullptr) {
    const std::vector<link::Datagram> sent = heartbeats(board.on_tick(at(ms)));
    REQUIRE(sent.size() == 1);
    const std::optional<link::BoardMessage> message = link::ServerLink{}.on_datagram(sent[0]);
    REQUIRE(message);
    REQUIRE(std::holds_alternative<link::Heartbeat>(message->payload));
    if (timestamp_ms) {
        *timestamp_ms = message->envelope.timestamp_ms;
    }
    return std::get<link::Heartbeat>(message->payload);
}

// 平地 3 m 的合成深度包成 TCP 幀（M2 spec Testing Decisions）。合成一次就好，每幀只換 frame_id 和時間
Bytes frame_bytes(std::uint32_t frame_id, std::uint64_t timestamp_ms) {
    static const std::vector<std::uint16_t> depth_mm =
        synthetic::synthesize_depth(synthetic::Scene{}, load_config(kConfigPath).camera, hover(3.0));
    const Intrinsics& k = load_config(kConfigPath).camera.depth;
    return link::encode_depth_frame(DepthFrame{frame_id, timestamp_ms, k.width, k.height, depth_mm});
}

Bytes concat(const std::vector<Bytes>& parts) {
    Bytes joined;
    for (const Bytes& part : parts) {
        joined.insert(joined.end(), part.begin(), part.end());
    }
    return joined;
}

Bytes slice(const Bytes& bytes, std::size_t from, std::size_t to) {
    return Bytes(bytes.begin() + static_cast<std::ptrdiff_t>(from), bytes.begin() + static_cast<std::ptrdiff_t>(to));
}

link::TcpOutcome feed(link::BoardLink& board, const Bytes& bytes, std::int64_t ms) {
    return board.on_tcp_bytes(bytes.data(), bytes.size(), at(ms));
}

}  // namespace

TEST_CASE("照 §4 表頭手寫的一幀切得出來：fps 1、heartbeat 的 timestamp 是幀的 sim time") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);
    // payload_size 38400 = 0x9600、frame_id 7、timestamp 123456 = 0x01E240、width 160 = 0xA0、height 120 = 0x78
    Bytes bytes = {0x00, 0x96, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0x40, 0xE2, 0x01, 0x00,
                   0x00, 0x00, 0x00, 0x00, 0xA0, 0x00, 0x78, 0x00};
    for (int i = 0; i < 160 * 120; ++i) {
        bytes.push_back(0xB8);  // 3000 mm = 0x0BB8，低位元組在前
        bytes.push_back(0x0B);
    }

    CHECK_FALSE(feed(board, bytes, 0).reconnect());
    std::optional<std::uint64_t> timestamp_ms;
    const link::Heartbeat heartbeat = heartbeat_at(board, 0, &timestamp_ms);

    CHECK(heartbeat.fps == 1);
    CHECK(timestamp_ms == std::optional<std::uint64_t>(123456));
}

TEST_CASE("表頭切在任意位置都切得出同一幀（§4 recv 一次不一定讀得滿）") {
    const Bytes bytes = frame_bytes(1, 5000);
    // 表頭的每個位置（含剛好 20 bytes），再加 payload 中間和最後一個 byte 前
    std::vector<std::size_t> splits;
    for (std::size_t at = 1; at <= 20; ++at) {
        splits.push_back(at);
    }
    splits.push_back(bytes.size() / 2);
    splits.push_back(bytes.size() - 1);

    for (const std::size_t at : splits) {
        CAPTURE(at);
        link::BoardLink board(load_config(kConfigPath), kSessionId);
        feed(board, slice(bytes, 0, at), 0);
        feed(board, slice(bytes, at, bytes.size()), 10);
        std::optional<std::uint64_t> timestamp_ms;
        CHECK(heartbeat_at(board, 10, &timestamp_ms).fps == 1);
        CHECK(timestamp_ms == std::optional<std::uint64_t>(5000));
    }
}

TEST_CASE("表頭一個 byte 一個 byte 進來也切得出來") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);
    const Bytes bytes = frame_bytes(1, 5000);

    for (std::size_t at = 0; at < 20; ++at) {
        feed(board, slice(bytes, at, at + 1), 0);
    }
    feed(board, slice(bytes, 20, bytes.size()), 0);

    CHECK(heartbeat_at(board, 0).fps == 1);
}

TEST_CASE("還沒收滿一幀時不算：fps 0、timestamp 沒有值") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);
    const Bytes bytes = frame_bytes(1, 5000);

    feed(board, slice(bytes, 0, bytes.size() - 1), 0);
    std::optional<std::uint64_t> timestamp_ms;

    CHECK(heartbeat_at(board, 0, &timestamp_ms).fps == 0);
    CHECK_FALSE(timestamp_ms);
}

TEST_CASE("一次收到好幾幀：每幀都算進 fps，timestamp 是最後一幀的（§4 只保留最新一幀、§9.2 fps）") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);

    feed(board, concat({frame_bytes(1, 5000), frame_bytes(2, 5033), frame_bytes(3, 5066)}), 0);
    std::optional<std::uint64_t> timestamp_ms;

    CHECK(heartbeat_at(board, 0, &timestamp_ms).fps == 3);
    CHECK(timestamp_ms == std::optional<std::uint64_t>(5066));
}

TEST_CASE("一幀半：先算完整的那一幀，剩下的半幀等後面的位元組補齊") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);
    const Bytes second = frame_bytes(2, 5033);
    const std::size_t half = second.size() / 2;

    feed(board, concat({frame_bytes(1, 5000), slice(second, 0, half)}), 0);
    std::optional<std::uint64_t> first_timestamp;
    CHECK(heartbeat_at(board, 0, &first_timestamp).fps == 1);
    CHECK(first_timestamp == std::optional<std::uint64_t>(5000));

    feed(board, slice(second, half, second.size()), 500);
    std::optional<std::uint64_t> second_timestamp;
    // 第一幀在 0 ms，到第 1000 ms 剛好 1 秒，只剩補齊的這一幀
    CHECK(heartbeat_at(board, 1000, &second_timestamp).fps == 1);
    CHECK(second_timestamp == std::optional<std::uint64_t>(5033));
}

TEST_CASE("只有深度、沒有 PX4 時 heartbeat 的 state 是 no_px4（§5 資料過期、§9.2）") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);

    feed(board, frame_bytes(1, 5000), 0);

    CHECK(name(heartbeat_at(board, 0).state) == "no_px4");
}

namespace {

// 改表頭的一個 u32 或 u16 欄位（little-endian），用來做錯亂的表頭
Bytes with_field(Bytes bytes, std::size_t offset, std::uint32_t value, int width_bytes) {
    for (int i = 0; i < width_bytes; ++i) {
        bytes[offset + static_cast<std::size_t>(i)] = static_cast<std::uint8_t>(value >> (8 * i));
    }
    return bytes;
}

constexpr std::size_t kPayloadSizeOffset = 0;  // §4 表頭的欄位位置
constexpr std::size_t kWidthOffset = 16;
constexpr std::size_t kHeightOffset = 18;

}  // namespace

TEST_CASE("payload_size 跟 width × height × 2 對不上：要求重連，不算這一幀（§4）") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);
    // 160 × 120 × 2 = 38400，差 2 bytes
    const Bytes bad = with_field(frame_bytes(1, 5000), kPayloadSizeOffset, 38398, 4);

    CHECK(feed(board, bad, 0).reconnect());
    CHECK(heartbeat_at(board, 0).fps == 0);
}

TEST_CASE("表頭自己對得上、但尺寸跟設定檔 camera.depth 不同：讀完表頭就要求重連（M2 03 的決定）") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);
    // 320 × 240 × 2 = 153600，只送表頭
    Bytes header = slice(frame_bytes(1, 5000), 0, 20);
    header = with_field(header, kPayloadSizeOffset, 153600, 4);
    header = with_field(header, kWidthOffset, 320, 2);
    header = with_field(header, kHeightOffset, 240, 2);

    CHECK(feed(board, header, 0).reconnect());
}

TEST_CASE("要求重連時回報錯亂的表頭，開發板程式才印得出收到的尺寸（M2 03 review A1）") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);
    Bytes header = slice(frame_bytes(9, 5000), 0, 20);
    header = with_field(header, kPayloadSizeOffset, 153600, 4);
    header = with_field(header, kWidthOffset, 320, 2);
    header = with_field(header, kHeightOffset, 240, 2);

    const link::TcpOutcome outcome = feed(board, header, 0);

    REQUIRE(outcome.corrupt_header);
    CHECK(outcome.corrupt_header->width == 320);
    CHECK(outcome.corrupt_header->height == 240);
    CHECK(outcome.corrupt_header->payload_size == 153600);
}

TEST_CASE("回報這次切出幾個完整的幀：只收到半個表頭是 0，開發板程式要等完整的一幀才算恢復（M2 03 review 第四輪 A1）") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);
    const Bytes one = frame_bytes(1, 5000);
    // 表頭的前 10 bytes：還沒錯亂，也還沒有幀
    const link::TcpOutcome half = feed(board, slice(one, 0, 10), 0);
    CHECK_FALSE(half.reconnect());
    CHECK(half.frames == 0);
    // 補齊這一幀，再加完整的兩幀：這次切出 3 幀
    CHECK(feed(board, concat({slice(one, 10, one.size()), frame_bytes(2, 5033), frame_bytes(3, 5066)}), 10).frames == 3);
}

TEST_CASE("沒有錯亂時不回報表頭") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);

    CHECK_FALSE(feed(board, frame_bytes(1, 5000), 0).corrupt_header);
}

TEST_CASE("只有寬或只有高跟設定檔不同也要求重連") {
    link::BoardLink wider(load_config(kConfigPath), kSessionId);
    link::BoardLink taller(load_config(kConfigPath), kSessionId);
    // 161 × 120 × 2 = 38640；160 × 121 × 2 = 38720
    Bytes width = with_field(slice(frame_bytes(1, 5000), 0, 20), kWidthOffset, 161, 2);
    width = with_field(width, kPayloadSizeOffset, 38640, 4);
    Bytes height = with_field(slice(frame_bytes(1, 5000), 0, 20), kHeightOffset, 121, 2);
    height = with_field(height, kPayloadSizeOffset, 38720, 4);

    CHECK(feed(wider, width, 0).reconnect());
    CHECK(feed(taller, height, 0).reconnect());
}

TEST_CASE("錯亂的表頭前面已經收完的幀照算") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);
    const Bytes bad = with_field(frame_bytes(2, 5033), kPayloadSizeOffset, 38398, 4);

    CHECK(feed(board, concat({frame_bytes(1, 5000), bad}), 0).reconnect());
    std::optional<std::uint64_t> timestamp_ms;
    CHECK(heartbeat_at(board, 0, &timestamp_ms).fps == 1);
    CHECK(timestamp_ms == std::optional<std::uint64_t>(5000));
}

TEST_CASE("要求重連之後，同一條連線再收到的位元組都不收；重連成功後從頭切") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);
    const Bytes bad = with_field(frame_bytes(1, 5000), kPayloadSizeOffset, 38398, 4);
    REQUIRE(feed(board, bad, 0).reconnect());

    // 錯亂之後的位元組在串流裡的位置對不上，就算看起來像一幀也不收
    CHECK(feed(board, frame_bytes(2, 5033), 10).reconnect());
    CHECK(heartbeat_at(board, 10).fps == 0);

    board.on_tcp_disconnected(at(20));
    board.on_tcp_connected(at(1020));
    CHECK_FALSE(feed(board, frame_bytes(3, 6000), 1030).reconnect());
    std::optional<std::uint64_t> timestamp_ms;
    CHECK(heartbeat_at(board, 1030, &timestamp_ms).fps == 1);
    CHECK(timestamp_ms == std::optional<std::uint64_t>(6000));
}

TEST_CASE("切到一半斷線：重連後從新的表頭開始切，不接舊的半幀（§4 斷線重連）") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);
    const Bytes old_frame = frame_bytes(1, 5000);

    feed(board, slice(old_frame, 0, 30), 0);
    board.on_tcp_disconnected(at(10));
    board.on_tcp_connected(at(1010));
    CHECK_FALSE(feed(board, frame_bytes(2, 6000), 1020).reconnect());
    std::optional<std::uint64_t> timestamp_ms;

    CHECK(heartbeat_at(board, 1020, &timestamp_ms).fps == 1);
    CHECK(timestamp_ms == std::optional<std::uint64_t>(6000));
}

TEST_CASE("收到斷線就丟掉切到一半的資料") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);

    feed(board, slice(frame_bytes(1, 5000), 0, 30), 0);
    board.on_tcp_disconnected(at(10));
    CHECK_FALSE(feed(board, frame_bytes(2, 6000), 1020).reconnect());

    CHECK(heartbeat_at(board, 1020).fps == 1);
}

TEST_CASE("只收到重連成功（沒先收到斷線）也丟掉切到一半的資料") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);

    feed(board, slice(frame_bytes(1, 5000), 0, 30), 0);
    board.on_tcp_connected(at(1010));
    CHECK_FALSE(feed(board, frame_bytes(2, 6000), 1020).reconnect());

    CHECK(heartbeat_at(board, 1020).fps == 1);
}

TEST_CASE("fps 只算最近 1 秒切出的幀：剛好 1000 ms 前的不算，999 ms 前的算（§9.2）") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);
    CHECK(heartbeat_at(board, 0).fps == 0);

    feed(board, frame_bytes(1, 5000), 0);
    feed(board, frame_bytes(2, 5033), 1);
    feed(board, frame_bytes(3, 5066), 500);
    // 第 1000 ms 的 heartbeat：0 ms 那一幀剛好 1000 ms 前，不算
    CHECK(heartbeat_at(board, 1000).fps == 2);
    // 第 2000 ms：都超過 1 秒了
    CHECK(heartbeat_at(board, 2000).fps == 0);
}

TEST_CASE("30 FPS 連續送 1 秒：fps 30") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);
    CHECK(heartbeat_at(board, 0).fps == 0);

    // 第 10、43、…、977 ms（每 33 或 34 ms 一幀），共 30 幀都在第 1000 ms 前 1 秒內
    for (std::uint32_t i = 0; i < 30; ++i) {
        const std::int64_t ms = 10 + static_cast<std::int64_t>(i) * 1000 / 30;
        feed(board, frame_bytes(i, 5000 + ms), ms);
    }

    CHECK(heartbeat_at(board, 1000).fps == 30);
}

TEST_CASE("1 秒內超過 65535 幀時 fps 送 65535，不會繞回小的數字（暫定編碼 fps 是 u16）") {
    // 1×1 的深度幀一幀只有 22 bytes，才湊得出 65536 幀
    Config config = load_config(kConfigPath);
    config.camera.depth = Intrinsics{1, 1, 1.0, 1.0, 0.5, 0.5};
    link::BoardLink board(config, kSessionId);
    const Bytes tiny = link::encode_depth_frame(DepthFrame{1, 5000, 1, 1, {3000}});
    Bytes many;
    for (int i = 0; i < 65536; ++i) {
        many.insert(many.end(), tiny.begin(), tiny.end());
    }

    feed(board, many, 0);

    CHECK(heartbeat_at(board, 0).fps == 65535);
}
