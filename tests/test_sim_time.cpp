#include <doctest/doctest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "core/config.h"
#include "core/decision_core.h"
#include "synthetic/synthetic_depth.h"

// sim time 倒退（dev_board_spec.md §5「sim time 倒退」）：例如 Gazebo 重置
using namespace dev_board;
using synthetic::Pose;
using synthetic::Scene;

namespace {

constexpr const char* kConfigPath = "config/dev_board.json";

Pose hover(double height_m) {
    Pose pose;
    pose.down_m = -height_m;
    return pose;
}

std::string name(const std::optional<SuggestReason>& reason) {
    if (!reason) {
        return "ok";
    }
    switch (*reason) {
        case SuggestReason::no_depth: return "no_depth";
        case SuggestReason::no_px4: return "no_px4";
        case SuggestReason::tilted: return "tilted";
        case SuggestReason::too_low: return "too_low";
        case SuggestReason::too_high: return "too_high";
        case SuggestReason::invalid_depth: return "invalid_depth";
        case SuggestReason::terrain: return "terrain";
        case SuggestReason::excluded: return "excluded";
    }
    return "?";
}

std::string name(const std::optional<CheckReason>& reason) {
    if (!reason) {
        return "ok";
    }
    switch (*reason) {
        case CheckReason::hole: return "hole";
        case CheckReason::rough: return "rough";
        case CheckReason::slope: return "slope";
        case CheckReason::invalid_depth: return "invalid_depth";
        case CheckReason::too_low: return "too_low";
        case CheckReason::too_high: return "too_high";
        case CheckReason::tilted: return "tilted";
        case CheckReason::moving: return "moving";
        case CheckReason::no_depth: return "no_depth";
        case CheckReason::no_px4: return "no_px4";
    }
    return "?";
}

// 0.5 × 0.5 m、0.5 m 深的坑，在 3 m 高確認時判 hole
Scene hole_ahead() {
    Scene scene;
    scene.pits.push_back({{0.5, 1.0, 0.0, 0.5}, 0.5});
    return scene;
}

// 一架飛機和它的判斷核心。本機時鐘每個動作往前走，跟 sim time 無關
class Flight {
public:
    explicit Flight(const Config& config) : config_(config), core_(config) {}

    // PX4 在 sim time t − 100、t、t + 100 ms 停在 pose，送一幀 sim time t 的深度。本機時鐘先走 step 毫秒。
    // 回傳這些事件的結果合起來
    Results look(const Scene& scene, const Pose& pose, std::uint32_t t) {
        now_ += step_ms_;
        Results results;
        for (const std::uint32_t px4 : {t - 100, t, t + 100}) {
            merge(results, px4_at(pose, px4));
        }
        merge(results, frame(scene, pose, t));
        return results;
    }

    // 只送一筆 sim time t 的姿態和位置
    Results px4_at(const Pose& pose, std::uint32_t t) {
        Results results = attitude_at(pose, t);
        merge(results, position_at(pose, t));
        return results;
    }
    Results attitude_at(const Pose& pose, std::uint32_t t) {
        return core_.on_attitude({t, pose.roll, pose.pitch, pose.yaw}, at(now_));
    }
    Results position_at(const Pose& pose, std::uint32_t t) {
        return core_.on_position({t, pose.north_m, pose.east_m, pose.down_m, 0.0, 0.0}, at(now_));
    }

    // 本機時鐘往前 ms
    Results tick(std::int64_t ms) {
        now_ += ms;
        return core_.on_tick(at(now_));
    }

    void set_step(std::int64_t ms) { step_ms_ = ms; }

    // 只送一幀 sim time t 的深度
    Results frame(const Scene& scene, const Pose& pose, std::uint32_t t) {
        return core_.on_depth({++frame_id_, t, config_.camera.depth.width, config_.camera.depth.height,
                               synthetic::synthesize_depth(scene, config_.camera, pose)},
                              at(now_));
    }

    Results request_suggestion(bool exclude_last = false) {
        return core_.on_suggest_request({++request_id_, exclude_last}, at(now_));
    }

    DropSuggestion suggest(bool exclude_last = false) {
        const Results results = request_suggestion(exclude_last);
        REQUIRE(results.drop_suggestion.has_value());
        return *results.drop_suggestion;
    }

    Results request_check() { return core_.on_check_request({++request_id_}, at(now_)); }

    // sim time t − 100 送一幀，按「確認」，從 t 起每 100 ms 送一幀，收滿 drop_check.frames 幀
    DropCheck check(const Scene& scene, const Pose& pose, std::uint32_t t) {
        look(scene, pose, t - 100);
        core_.on_check_request({++request_id_}, at(now_));
        for (int i = 0; i < config_.drop_check.frames; ++i) {
            const Results results = look(scene, pose, t + 100u * static_cast<std::uint32_t>(i));
            if (results.drop_check) {
                return *results.drop_check;
            }
        }
        FAIL("the check has no result");
        return {};
    }

private:
    static Now at(std::int64_t ms) { return Now{} + std::chrono::milliseconds(ms); }

    // 後面的事件有的結果蓋過前面的
    static void merge(Results& into, const Results& from) {
        if (from.height) {
            into.height = from.height;
        }
        if (from.drop_check) {
            into.drop_check = from.drop_check;
        }
        if (from.drop_suggestion) {
            into.drop_suggestion = from.drop_suggestion;
        }
    }

    Config config_;
    DecisionCore core_;
    std::uint32_t frame_id_ = 0;
    std::uint32_t request_id_ = 0;
    std::int64_t now_ = 0;
    std::int64_t step_ms_ = 100;
};

// 推薦點離世界原點多遠
double from_origin(const DropPoint& p) { return std::hypot(p.north_m, p.east_m); }

// 兩個推薦點的水平距離
double apart(const DropPoint& a, const DropPoint& b) { return std::hypot(a.north_m - b.north_m, a.east_m - b.east_m); }

constexpr std::uint32_t kFiveMinutesMs = 5 * 60 * 1000;

}  // namespace

// 判 hole 加入排除清單後 sim time 倒退：清單清空，推薦不會回 excluded，也不會避開原來的點
TEST_CASE("sim time: going back clears the places a check found to be a hole") {
    const Config config = load_config(kConfigPath);
    Flight flight(config);
    REQUIRE(name(flight.check(hole_ahead(), hover(3.0), 5000).reason) == "hole");
    flight.look({}, hover(7.5), 1000);
    const DropSuggestion result = flight.suggest();
    REQUIRE(result.ok);
    CHECK(from_origin(*result.point) == 0.0);
    for (const PlaceCheck& p : result.places) {
        CHECK(name(p.reason) != "excluded");
    }
}

// 上一次推薦的點也清掉：倒退後的「換一個」沒有可排除的點，照常搜尋
TEST_CASE("sim time: going back forgets the last suggested point") {
    const Config config = load_config(kConfigPath);
    Flight flight(config);
    flight.look({}, hover(7.5), 5000);
    const DropSuggestion first = flight.suggest();
    REQUIRE(first.ok);
    flight.look({}, hover(7.5), 1000);
    const DropSuggestion second = flight.suggest(true);
    REQUIRE(second.ok);
    CHECK(apart(*first.point, *second.point) == 0.0);
}

// 比上一筆小不到 1 秒是亂序，不清空；剛好 1 秒就清空。深度幀和 PX4 各自跟自己的上一筆比
TEST_CASE("sim time: going back by 1 s or more clears, less is just out of order") {
    const Config config = load_config(kConfigPath);
    Flight flight(config);
    // 最後一幀 5900 ms，最後一筆 PX4 6000 ms
    REQUIRE(name(flight.check(hole_ahead(), hover(3.0), 5000).reason) == "hole");
    bool avoided = false;
    SUBCASE("a frame 999 ms back") {
        flight.frame({}, hover(7.5), 4901);
        avoided = true;
    }
    SUBCASE("a frame 1 s back") { flight.frame({}, hover(7.5), 4900); }
    SUBCASE("PX4 999 ms back") {
        flight.px4_at(hover(7.5), 5001);
        avoided = true;
    }
    SUBCASE("an attitude 1 s back") { flight.attitude_at(hover(7.5), 5000); }
    SUBCASE("a position 1 s back") { flight.position_at(hover(7.5), 5000); }
    flight.look({}, hover(7.5), 5500);
    const DropSuggestion result = flight.suggest();
    REQUIRE(result.ok);
    CHECK((from_origin(*result.point) >= 2.0) == avoided);
}

// 最後已知的 sim time 一起重設：倒退前跑到 400 秒，倒退後新加入的排除點不會被舊的 sim time 判成到期
TEST_CASE("sim time: after going back, new exclusions expire by the new sim time") {
    const Config config = load_config(kConfigPath);
    Flight flight(config);
    flight.look({}, hover(7.5), 400000);
    SUBCASE("a check that finds a hole") {
        REQUIRE(name(flight.check(hole_ahead(), hover(3.0), 1000).reason) == "hole");
        flight.look({}, hover(7.5), 3000);
        const DropSuggestion result = flight.suggest();
        REQUIRE(result.ok);
        CHECK(from_origin(*result.point) >= 2.0);
    }
    SUBCASE("another one") {
        flight.look({}, hover(7.5), 1000);
        const DropSuggestion first = flight.suggest();
        flight.look({}, hover(7.5), 2000);
        const DropSuggestion second = flight.suggest(true);
        REQUIRE(first.ok);
        REQUIRE(second.ok);
        CHECK(apart(*first.point, *second.point) >= 2.0);
        // 5 分鐘（新的 sim time）後到期
        flight.look({}, hover(7.5), 2100 + kFiveMinutesMs - 100);
        const DropSuggestion later = flight.suggest();
        REQUIRE(later.ok);
        CHECK(apart(*first.point, *later.point) == 0.0);
    }
}

// 還沒用掉的最新一幀丟掉：倒退後推薦等新時間軸的幀
TEST_CASE("sim time: going back drops the newest frame not used yet") {
    const Config config = load_config(kConfigPath);
    Flight flight(config);
    flight.look({}, hover(7.5), 5000);
    flight.px4_at(hover(7.5), 900);
    CHECK_FALSE(flight.request_suggestion().drop_suggestion.has_value());
    flight.px4_at(hover(7.5), 1000);
    const Results results = flight.frame({}, hover(7.5), 1000);
    REQUIRE(results.drop_suggestion.has_value());
    CHECK(results.drop_suggestion->ok);
    CHECK(results.drop_suggestion->frame_timestamp == 1000);
}

// 等待內插的幀和它後面的那一幀都丟掉：它們等不到新時間軸的 PX4，留著的話會內插不到，
// 讓收幀中的確認回 no_px4
TEST_CASE("sim time: going back drops the frames waiting for PX4") {
    const Config config = load_config(kConfigPath);
    Flight flight(config);
    flight.look({}, hover(3.0), 5000);
    REQUIRE_FALSE(flight.request_check().drop_check.has_value());
    REQUIRE_FALSE(flight.frame({}, hover(3.0), 5150).height.has_value());  // PX4 只到 5100 ms，等後一筆
    REQUIRE_FALSE(flight.frame({}, hover(3.0), 5160).height.has_value());  // 排在它後面
    const Results results = flight.look({}, hover(3.0), 1000);           // 先到的 PX4 900 ms 倒退
    CHECK(results.height->agl.has_value());
    CHECK_FALSE(results.drop_check.has_value());
    const Results later = flight.tick(150);
    CHECK_FALSE(later.height.has_value());
    CHECK_FALSE(later.drop_check.has_value());
}

// 深度先倒退，PX4 接著送新時間軸：PX4 不會再清一次，等待中的新幀照常算
TEST_CASE("sim time: the other source following the new time does not clear again") {
    const Config config = load_config(kConfigPath);
    Flight flight(config);
    flight.look({}, hover(7.5), 5000);
    flight.frame({}, hover(7.5), 1000);
    CHECK_FALSE(flight.request_suggestion().drop_suggestion.has_value());
    flight.px4_at(hover(7.5), 900);
    const Results results = flight.px4_at(hover(7.5), 1000);
    REQUIRE(results.drop_suggestion.has_value());
    CHECK(results.drop_suggestion->ok);
    CHECK(results.drop_suggestion->frame_timestamp == 1000);
}

// 確認已收的幀丟掉，期限不變：倒退前收到 5 幀坑，倒退後重新收 10 幀
TEST_CASE("sim time: going back drops the frames a check has collected, keeping its deadline") {
    const Config config = load_config(kConfigPath);
    Flight flight(config);
    flight.look({}, hover(3.0), 4900);
    REQUIRE_FALSE(flight.request_check().drop_check.has_value());
    for (std::uint32_t t = 5000; t <= 5400; t += 100) {
        REQUIRE_FALSE(flight.look(hole_ahead(), hover(3.0), t).drop_check.has_value());
    }
    std::optional<DropCheck> result;
    SUBCASE("10 new frames in time") {
        flight.set_step(50);
        for (std::uint32_t t = 1000; t <= 1900 && !result; t += 100) {
            result = flight.look({}, hover(3.0), t).drop_check;
        }
        REQUIRE(result.has_value());
        CHECK(result->ok);
        CHECK(result->frames.size() == 10);
    }
    // 請求後 500 ms 倒退，之後每 100 ms 一幀：1.5 秒時只收到 9 幀
    SUBCASE("the deadline does not move") {
        for (std::uint32_t t = 1000; t <= 3000 && !result; t += 100) {
            result = flight.look({}, hover(3.0), t).drop_check;
        }
        REQUIRE(result.has_value());
        CHECK(name(result->reason) == "no_depth");
        CHECK(result->frames.size() == 9);
        CHECK(result->counts.empty());
    }
}
