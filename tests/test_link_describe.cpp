#include <doctest/doctest.h>

#include <map>
#include <optional>
#include <string>

#include "core/config.h"
#include "link/board_link.h"
#include "link/describe.h"
#include "link/messages.h"

// 訊息印成一行（M2 04 假 server 的格式，M2 08 離線回放用同一份）：欄位名稱照 dev_board_spec.md §9.2，
// 期望的字串照格式手寫
using namespace dev_board;

namespace {

link::Envelope envelope(std::optional<std::uint64_t> timestamp_ms = 1234) { return {7, 2, timestamp_ms}; }

}  // namespace

TEST_CASE("height：agl 印到公釐，沒有值印 null；外層欄位接在後面") {
    CHECK(link::describe({envelope(), link::Height{3.0}}) == "height agl=3.000 session_id=7 seq=2 timestamp=1234");
    CHECK(link::describe({envelope(std::nullopt), link::Height{std::nullopt}}) ==
          "height agl=null session_id=7 seq=2 timestamp=null");
}

TEST_CASE("heartbeat 和 ack 用 spec 的字串") {
    CHECK(link::describe({envelope(), link::Heartbeat{DataState::no_px4, 29}}) ==
          "heartbeat state=no_px4 fps=29 session_id=7 seq=2 timestamp=1234");
    CHECK(link::describe({envelope(), link::Ack{link::AckType::drop_check, 3}}) ==
          "ack ack_type=drop_check request_id=3 session_id=7 seq=2 timestamp=1234");
    CHECK(link::describe_ack(link::Ack{link::AckType::suggest_request, 5}) == "ack ack_type=suggest_request request_id=5");
}

TEST_CASE("drop_check：合格不印 counts，不合格印 counts（照 enum 的順序）") {
    link::DropCheck ok{4, 9, 1000, true, std::nullopt, {}};
    CHECK(link::describe({envelope(), ok}) ==
          "drop_check request_id=4 request_session_id=9 frame_timestamp=1000 ok=true reason=null "
          "session_id=7 seq=2 timestamp=1234");

    link::DropCheck failed{4, 9, std::nullopt, false, CheckReason::hole, {{CheckReason::slope, 1}, {CheckReason::hole, 2}}};
    CHECK(link::describe({envelope(), failed}) ==
          "drop_check request_id=4 request_session_id=9 frame_timestamp=null ok=false reason=hole "
          "counts={hole:2,slope:1} session_id=7 seq=2 timestamp=1234");
}

TEST_CASE("drop_suggestion：找到印位置欄位（公尺到公釐、沒有值 null），找不到印 counts") {
    DropPoint point{320, 240, 1.5, -0.25, 10.0, 20.0, 0.0, 3.0, std::nullopt};
    link::DropSuggestion found{1, 9, 500, true, point, std::nullopt, {}};
    CHECK(link::describe({envelope(), found}) ==
          "drop_suggestion request_id=1 request_session_id=9 frame_timestamp=500 ok=true pixel_u=320 pixel_v=240 "
          "forward_m=1.500 right_m=-0.250 north_m=10.000 east_m=20.000 down_m=0.000 depth_m=3.000 "
          "height_diff_m=null reason=null session_id=7 seq=2 timestamp=1234");

    link::DropSuggestion none{1, 9, 500, false, std::nullopt, SuggestReason::terrain,
                              {{SuggestReason::terrain, 4}, {SuggestReason::too_high, 2}}};
    CHECK(link::describe({envelope(), none}) ==
          "drop_suggestion request_id=1 request_session_id=9 frame_timestamp=500 ok=false reason=terrain "
          "counts={too_high:2,terrain:4} session_id=7 seq=2 timestamp=1234");
}

TEST_CASE("開發板送出的 datagram 解碼後印成一行；解不出來的印位元組數") {
    link::BoardLink board(load_config("config/dev_board.json"), 0x2A);

    // 什麼都沒收過的第一次時間前進：height（agl 沒有值，核心狀態 no_depth）、heartbeat（fps 0），seq 0、1，timestamp 沒有值
    const std::vector<link::Datagram> sent = board.on_tick(Now{});

    REQUIRE(sent.size() == 2);
    CHECK(link::describe(sent[0]) == "height agl=null session_id=42 seq=0 timestamp=null");
    CHECK(link::describe(sent[1]) == "heartbeat state=no_depth fps=0 session_id=42 seq=1 timestamp=null");
    CHECK(link::describe(link::Datagram{1, 2, 3}) == "undecodable datagram: 3 bytes");
}
