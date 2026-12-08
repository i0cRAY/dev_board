#include <doctest/doctest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

#include "core/config.h"
#include "link/board_link.h"
#include "link/server_link.h"
#include "link_test_support.h"
#include "test_support.h"

// heartbeat：開發板端 link 送、server 端 link 收（dev_board_spec.md §9.1、§9.2，M2 02）
using namespace dev_board;
using namespace test_support;

namespace {

constexpr const char* kConfigPath = "config/dev_board.json";
constexpr std::uint32_t kSessionId = 0x12345678;

Now at(std::int64_t ms) { return Now{} + std::chrono::milliseconds(ms); }

}  // namespace

TEST_CASE("沒有資料時 heartbeat 是 no_depth、timestamp 沒有值、fps 0（manual-tests 2.1）") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);
    link::ServerLink server;

    const std::vector<link::Datagram> sent = heartbeats(board.on_tick(at(0)));

    REQUIRE(sent.size() == 1);
    const std::optional<link::BoardMessage> message = server.on_datagram(sent[0]);
    REQUIRE(message);
    CHECK(message->envelope.session_id == kSessionId);
    CHECK_FALSE(message->envelope.timestamp_ms);
    REQUIRE(std::holds_alternative<link::Heartbeat>(message->payload));
    const auto& heartbeat = std::get<link::Heartbeat>(message->payload);
    CHECK(name(heartbeat.state) == "no_depth");
    CHECK(heartbeat.fps == 0);
}

namespace {

// 從 from_ms 到 to_ms（含）每 step_ms 時間前進一次，回傳途中送出的 heartbeat
std::vector<link::Datagram> run(link::BoardLink& board, std::int64_t from_ms, std::int64_t to_ms,
                                std::int64_t step_ms) {
    std::vector<link::Datagram> sent;
    for (std::int64_t ms = from_ms; ms <= to_ms; ms += step_ms) {
        for (link::Datagram& datagram : heartbeats(board.on_tick(at(ms)))) {
            sent.push_back(std::move(datagram));
        }
    }
    return sent;
}

}  // namespace

TEST_CASE("heartbeat 1 Hz：上一則之後 1000 ms 才送下一則（§9.2）") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);

    CHECK(run(board, 0, 999, 1).size() == 1);
    CHECK(run(board, 1000, 1000, 1).size() == 1);
    // 開發板程式每 50 ms 時間前進一次：3 秒內第 0、1000、2000 ms 各一則
    CHECK(run(board, 1050, 2950, 50).size() == 1);
}

TEST_CASE("時間前進晚到時，heartbeat 照原本的時間表送，不會越來越晚（§9.2 1 Hz）") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);

    CHECK(heartbeats(board.on_tick(at(0))).size() == 1);
    CHECK(heartbeats(board.on_tick(at(1001))).size() == 1);
    // 從 1000 ms 排下去是 2000 ms，不是 2001 ms
    CHECK(heartbeats(board.on_tick(at(2000))).size() == 1);
}

TEST_CASE("時間前進中斷很久之後只送一則 heartbeat，1 秒後才送下一則") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);

    CHECK(heartbeats(board.on_tick(at(0))).size() == 1);
    CHECK(heartbeats(board.on_tick(at(3500))).size() == 1);
    CHECK(heartbeats(board.on_tick(at(3550))).size() == 0);
    CHECK(heartbeats(board.on_tick(at(4499))).size() == 0);
    CHECK(heartbeats(board.on_tick(at(4500))).size() == 1);
}

TEST_CASE("中斷剛好一個週期以上時也從現在重排：落在排定時間上的那一則之後不會馬上再送") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);

    CHECK(heartbeats(board.on_tick(at(0))).size() == 1);
    CHECK(heartbeats(board.on_tick(at(2000))).size() == 1);  // 排定 1000，往後排是 2000，剛好等於現在
    CHECK(heartbeats(board.on_tick(at(2050))).size() == 0);
    CHECK(heartbeats(board.on_tick(at(3000))).size() == 1);
}

TEST_CASE("每則送出的訊息 seq 都比上一則多 1，heartbeat 和 height 共用（§9.1 每個發送端各自遞增）") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);
    link::ServerLink server;

    // 沒有資料：每次時間前進都送一則沒有值的 height（M2 04），第 0、1000、2000 ms 再各加一則 heartbeat
    std::vector<link::Datagram> sent;
    for (std::int64_t ms = 0; ms <= 2000; ms += 50) {
        for (link::Datagram& datagram : board.on_tick(at(ms))) {
            sent.push_back(std::move(datagram));
        }
    }

    REQUIRE(sent.size() == 41 + 3);
    std::vector<std::uint32_t> seqs;
    for (const link::Datagram& datagram : sent) {
        const std::optional<link::BoardMessage> message = server.on_datagram(datagram);
        REQUIRE(message);
        seqs.push_back(message->envelope.seq);
    }
    for (std::size_t i = 1; i < seqs.size(); ++i) {
        CAPTURE(i);
        CHECK(seqs[i] == seqs[i - 1] + 1);
    }
}

TEST_CASE("heartbeat 的位元組照暫定編碼表：21 bytes、little-endian（M2 spec「暫定編碼」）") {
    link::BoardLink board(load_config(kConfigPath), kSessionId);

    const std::vector<link::Datagram> sent = heartbeats(board.on_tick(at(0)));

    REQUIRE(sent.size() == 1);
    const link::Datagram& bytes = sent[0];
    // type u8＋session_id u32＋seq u32＋timestamp（旗標 u8＋u64）＋state u8＋fps u16 = 1+4+4+9+1+2
    REQUIRE(bytes.size() == 21);
    CHECK(bytes[0] == 7);  // heartbeat：§9.2 表格第 7 種
    CHECK(bytes[1] == 0x78);  // session_id 0x12345678，低位元組在前
    CHECK(bytes[2] == 0x56);
    CHECK(bytes[3] == 0x34);
    CHECK(bytes[4] == 0x12);
    // bytes[5..8] 是 seq，起始值 spec 沒規定，不檢查
    CHECK(bytes[9] == 0);  // timestamp 沒有值：旗標 0，後面 8 bytes 照樣佔位
    for (std::size_t i = 10; i < 18; ++i) {
        CHECK(bytes[i] == 0);
    }
    CHECK(bytes[18] == 1);  // no_depth：DataState 宣告順序 ok、no_depth、no_px4 從 0 排
    CHECK(bytes[19] == 0);  // fps 0
    CHECK(bytes[20] == 0);
}

namespace {

// 照暫定編碼表手寫的 heartbeat：session_id 0x0A0B0C0D、seq 0x01020304、timestamp 沒有值、state ok、fps 0
link::Datagram heartbeat_bytes() {
    return {7, 0x0D, 0x0C, 0x0B, 0x0A, 0x04, 0x03, 0x02, 0x01, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
}

}  // namespace

TEST_CASE("server 端解得出照暫定編碼表手寫的 heartbeat") {
    link::ServerLink server;

    link::Datagram bytes = heartbeat_bytes();
    bytes[9] = 1;  // timestamp 有值：123250 = 0x01E172
    bytes[10] = 0x72;
    bytes[11] = 0xE1;
    bytes[12] = 0x01;
    bytes[18] = 2;  // no_px4
    bytes[19] = 0x2C;  // fps 300 = 0x012C
    bytes[20] = 0x01;
    const std::optional<link::BoardMessage> message = server.on_datagram(bytes);

    REQUIRE(message);
    CHECK(message->envelope.session_id == 0x0A0B0C0D);
    CHECK(message->envelope.seq == 0x01020304);
    CHECK(message->envelope.timestamp_ms == std::optional<std::uint64_t>(123250));
    const auto& heartbeat = std::get<link::Heartbeat>(message->payload);
    CHECK(name(heartbeat.state) == "no_px4");
    CHECK(heartbeat.fps == 300);
}

TEST_CASE("state 代碼 0 解成 ok（暫定編碼：DataState 宣告順序 ok、no_depth、no_px4 從 0 排）") {
    link::ServerLink server;

    const std::optional<link::BoardMessage> message = server.on_datagram(heartbeat_bytes());

    REQUIRE(message);
    CHECK(name(std::get<link::Heartbeat>(message->payload).state) == "ok");
}

TEST_CASE("解不出來的 datagram 回空的：長度不對") {
    link::ServerLink server;
    link::Datagram shorter = heartbeat_bytes();
    shorter.pop_back();
    link::Datagram longer = heartbeat_bytes();
    longer.push_back(0);

    CHECK_FALSE(server.on_datagram({}));
    CHECK_FALSE(server.on_datagram(shorter));
    CHECK_FALSE(server.on_datagram(longer));
}

TEST_CASE("解不出來的 datagram 回空的：不認得的訊息種類") {
    link::ServerLink server;
    link::Datagram unknown = heartbeat_bytes();
    unknown[0] = 0;
    link::Datagram past_table = heartbeat_bytes();
    past_table[0] = 8;

    CHECK_FALSE(server.on_datagram(unknown));
    CHECK_FALSE(server.on_datagram(past_table));
}

TEST_CASE("解不出來的 datagram 回空的：state 和旗標不認得的代碼") {
    link::ServerLink server;
    link::Datagram state = heartbeat_bytes();
    state[18] = 3;  // DataState 只有 0～2
    link::Datagram flag = heartbeat_bytes();
    flag[9] = 2;  // 旗標只有 0、1

    CHECK_FALSE(server.on_datagram(state));
    CHECK_FALSE(server.on_datagram(flag));
}
