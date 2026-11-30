#include <doctest/doctest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "core/config.h"
#include "core/decision_core.h"
#include "synthetic/synthetic_depth.h"

// 資料過期和等內插（dev_board_spec.md §5「資料過期」、第 2 步）
using namespace dev_board;
using synthetic::Pose;

namespace {

constexpr const char* kConfigPath = "config/dev_board.json";

Now at(std::int64_t ms) { return Now{} + std::chrono::milliseconds(ms); }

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

std::string name(DataState state) {
    switch (state) {
        case DataState::ok: return "ok";
        case DataState::no_depth: return "no_depth";
        case DataState::no_px4: return "no_px4";
    }
    return "?";
}

// 離平地 3 m 停著的飛機。PX4 的時間 = 深度的 sim time + px4_offset_ms；本機時鐘另外帶
class Link {
public:
    explicit Link(const Config& config)
        : config_(config), core_(config), depth_(synthetic::synthesize_depth({}, config.camera, hover(3.0))) {}

    // 之後的幀改成 scene
    void set_scene(const synthetic::Scene& scene) {
        depth_ = synthetic::synthesize_depth(scene, config_.camera, hover(3.0));
    }

    Results attitude(std::int64_t sim_ms, std::int64_t now_ms) {
        return core_.on_attitude({px4_time(sim_ms), 0.0, 0.0, 0.0}, at(now_ms));
    }
    Results position(std::int64_t sim_ms, std::int64_t now_ms) {
        return core_.on_position({px4_time(sim_ms), 0.0, 0.0, -3.0, 0.0, 0.0}, at(now_ms));
    }
    void px4(std::int64_t sim_ms, std::int64_t now_ms) {
        attitude(sim_ms, now_ms);
        position(sim_ms, now_ms);
    }
    Results frame(std::int64_t sim_ms, std::int64_t now_ms) {
        return core_.on_depth({++frame_id_, static_cast<std::uint64_t>(sim_ms), config_.camera.depth.width,
                               config_.camera.depth.height, depth_},
                              at(now_ms));
    }
    // sim time 和本機時鐘一起走，每 step_ms 送一次 PX4 和（depth 為 true 時）同一時間的深度幀
    void run(std::int64_t from_ms, std::int64_t to_ms, bool depth = true, bool with_px4 = true,
             std::int64_t step_ms = 100) {
        for (std::int64_t t = from_ms; t <= to_ms; t += step_ms) {
            if (with_px4) {
                px4(t, t);
            }
            if (depth) {
                frame(t, t);
            }
        }
    }

    Results tick(std::int64_t now_ms) { return core_.on_tick(at(now_ms)); }
    Results suggest(std::int64_t now_ms) { return core_.on_suggest_request({++request_id_}, at(now_ms)); }
    Results check(std::int64_t now_ms) { return core_.on_check_request({++request_id_}, at(now_ms)); }

    void set_px4_offset(std::int64_t ms) { px4_offset_ms_ = ms; }

private:
    std::uint32_t px4_time(std::int64_t sim_ms) const { return static_cast<std::uint32_t>(sim_ms + px4_offset_ms_); }

    Config config_;
    DecisionCore core_;
    std::vector<std::uint16_t> depth_;
    std::uint32_t frame_id_ = 0;
    std::uint32_t request_id_ = 0;
    std::int64_t px4_offset_ms_ = 0;
};

// 推薦、確認、高度在 now_ms 都回 expected
void all_report(Link& link, std::int64_t now_ms, const std::string& expected) {
    const Results tick = link.tick(now_ms);
    REQUIRE(tick.height.has_value());
    CHECK(name(tick.height->state) == expected);
    CHECK_FALSE(tick.height->agl.has_value());

    const Results suggestion = link.suggest(now_ms);
    REQUIRE(suggestion.drop_suggestion.has_value());
    CHECK_FALSE(suggestion.drop_suggestion->ok);
    CHECK(name(suggestion.drop_suggestion->reason) == expected);

    const Results check = link.check(now_ms);
    REQUIRE(check.drop_check.has_value());
    CHECK_FALSE(check.drop_check->ok);
    CHECK(name(check.drop_check->reason) == expected);
    CHECK(check.drop_check->counts.empty());
}

}  // namespace

TEST_CASE("stale: depth stopped for more than 500 ms is no_depth") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    link.run(1100, 2000, false);  // PX4 照常，深度停在 1000 ms
    all_report(link, 1501, "no_depth");
}

TEST_CASE("stale: PX4 stopped for more than 500 ms is no_px4") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    SUBCASE("both") { link.run(1100, 2000, true, false); }
    SUBCASE("attitude") {
        for (std::int64_t t = 1100; t <= 2000; t += 100) {
            link.position(t, t);
            link.frame(t, t);
        }
    }
    SUBCASE("position") {
        for (std::int64_t t = 1100; t <= 2000; t += 100) {
            link.attitude(t, t);
            link.frame(t, t);
        }
    }
    all_report(link, 1501, "no_px4");
}

TEST_CASE("stale: no depth frame yet is no_depth") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    SUBCASE("nothing at all") {}
    SUBCASE("only PX4") { link.run(0, 300, false); }
    all_report(link, 300, "no_depth");
}

TEST_CASE("stale: no PX4 yet is no_px4") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 300, true, false);
    all_report(link, 300, "no_px4");
}

TEST_CASE("stale: data exactly 500 ms old is still used") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    CHECK_FALSE(link.tick(1500).height.has_value());
    const Results suggestion = link.suggest(1500);
    REQUIRE(suggestion.drop_suggestion.has_value());
    CHECK(suggestion.drop_suggestion->ok);
}

// 請求後收到坑的幀，之後停掉一路資料：最後一筆超過 500 ms 的第一個事件就回，不等 1.5 秒
TEST_CASE("stale: a check collecting frames answers once data goes stale, counting the frames it has") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    REQUIRE_FALSE(link.check(1000).drop_check.has_value());
    synthetic::Scene pit;
    pit.pits.push_back({{-0.25, 0.25, -0.25, 0.25}, 0.5});
    link.set_scene(pit);
    link.run(1100, 1400);
    std::string expected;
    int frames = 4;
    SUBCASE("depth stops") {
        link.run(1500, 1900, false);
        expected = "no_depth";
    }
    SUBCASE("PX4 stops") {
        // 幀的時間跟最後一筆 PX4 一樣，內插得到；PX4 過期前收到的 5 幀照常算
        for (std::int64_t t = 1500; t <= 1900; t += 100) {
            link.frame(1400, t);
        }
        expected = "no_px4";
        frames = 9;
    }
    CHECK_FALSE(link.tick(1900).drop_check.has_value());
    const Results results = link.tick(1901);
    REQUIRE(results.drop_check.has_value());
    CHECK_FALSE(results.drop_check->ok);
    CHECK(name(results.drop_check->reason) == expected);
    CHECK(results.drop_check->counts == std::map<CheckReason, int>{{CheckReason::hole, frames}});
    CHECK(results.drop_check->frames.size() == static_cast<std::size_t>(frames));
}
