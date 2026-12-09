#include <doctest/doctest.h>

#include "core/decision_core.h"
#include "link/messages.h"

using namespace dev_board;

// 期望值照 dev_board_spec.md 手寫（E-1），不是跑程式得到的

TEST_CASE("§7、§9.2：CheckReason 對到 drop_check 的 reason 字串") {
    CHECK(to_string(CheckReason::hole) == "hole");
    CHECK(to_string(CheckReason::rough) == "rough");
    CHECK(to_string(CheckReason::slope) == "slope");
    CHECK(to_string(CheckReason::invalid_depth) == "invalid_depth");
    CHECK(to_string(CheckReason::too_low) == "too_low");
    CHECK(to_string(CheckReason::too_high) == "too_high");
    CHECK(to_string(CheckReason::tilted) == "tilted");
    CHECK(to_string(CheckReason::moving) == "moving");
    CHECK(to_string(CheckReason::no_depth) == "no_depth");
    CHECK(to_string(CheckReason::no_px4) == "no_px4");
}

TEST_CASE("§8.6、§9.2：SuggestReason 對到 drop_suggestion 的 reason 字串") {
    CHECK(to_string(SuggestReason::no_depth) == "no_depth");
    CHECK(to_string(SuggestReason::no_px4) == "no_px4");
    CHECK(to_string(SuggestReason::tilted) == "tilted");
    CHECK(to_string(SuggestReason::too_low) == "too_low");
    CHECK(to_string(SuggestReason::too_high) == "too_high");
    CHECK(to_string(SuggestReason::invalid_depth) == "invalid_depth");
    CHECK(to_string(SuggestReason::terrain) == "terrain");
    CHECK(to_string(SuggestReason::excluded) == "excluded");
}

TEST_CASE("§9.2：DataState 對到 heartbeat 的 state 字串") {
    CHECK(to_string(DataState::ok) == "ok");
    CHECK(to_string(DataState::no_depth) == "no_depth");
    CHECK(to_string(DataState::no_px4) == "no_px4");
}

TEST_CASE("§9.2：AckType 對到訊息種類的字串") {
    CHECK(link::to_string(link::AckType::suggest_request) == "suggest_request");
    CHECK(link::to_string(link::AckType::check_request) == "check_request");
    CHECK(link::to_string(link::AckType::drop_suggestion) == "drop_suggestion");
    CHECK(link::to_string(link::AckType::drop_check) == "drop_check");
}
