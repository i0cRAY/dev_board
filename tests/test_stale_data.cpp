#include <doctest/doctest.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "core/config.h"
#include "core/decision_core.h"
#include "synthetic/synthetic_depth.h"
#include "test_support.h"

// 資料過期和等內插（dev_board_spec.md §5「資料過期」、第 2 步）
using namespace dev_board;
using namespace test_support;
using synthetic::Pose;

namespace {

constexpr const char* kConfigPath = "config/dev_board.json";

Now at(std::int64_t ms) { return Now{} + std::chrono::milliseconds(ms); }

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
    std::uint32_t last_frame_id() const { return frame_id_; }
    std::uint32_t last_request_id() const { return request_id_; }
    Results frame(std::int64_t sim_ms, std::int64_t now_ms) {
        return core_.on_depth({++frame_id_, static_cast<std::uint64_t>(sim_ms), config_.camera.depth.width,
                               config_.camera.depth.height, depth_},
                              at(now_ms));
    }
    // sim time 和本機時鐘一起走，每 step_ms 送一次 PX4 和（depth 為 true 時）同一時間的深度幀。
    // 回傳途中最後一個確認結果
    std::optional<DropCheck> run(std::int64_t from_ms, std::int64_t to_ms, bool depth = true, bool with_px4 = true,
                                 std::int64_t step_ms = 100) {
        std::optional<DropCheck> check;
        const auto keep = [&check](const Results& results) {
            if (results.drop_check) {
                check = results.drop_check;
            }
        };
        for (std::int64_t t = from_ms; t <= to_ms; t += step_ms) {
            if (with_px4) {
                keep(attitude(t, t));
                keep(position(t, t));
            }
            if (depth) {
                keep(frame(t, t));
            }
        }
        return check;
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

// §5 第 2 步：後一筆還沒到時先等，100 ms 內到了就用它內插
TEST_CASE("interpolation: a frame waits for the later PX4 samples and is used when they arrive") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    CHECK_FALSE(link.frame(1050, 1050).height.has_value());
    CHECK_FALSE(link.attitude(1100, 1080).height.has_value());
    const Results results = link.position(1100, 1090);
    REQUIRE(results.height.has_value());
    CHECK(results.height->state == DataState::ok);
    REQUIRE(results.height->agl.has_value());
    CHECK(std::abs(*results.height->agl - 3.0) < 0.005);
}

// 等了 100 ms（本機時鐘）後一筆還沒到：最後一筆跟幀時間差 ≤ 100 ms 就直接用
TEST_CASE("interpolation: after waiting 100 ms the last PX4 sample within 100 ms is used as it is") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    CHECK_FALSE(link.frame(1100, 1050).height.has_value());
    CHECK_FALSE(link.tick(1149).height.has_value());
    const Results results = link.tick(1150);
    REQUIRE(results.height.has_value());
    CHECK(results.height->state == DataState::ok);
    REQUIRE(results.height->agl.has_value());
    CHECK(std::abs(*results.height->agl - 3.0) < 0.005);
}

// 等了 100 ms，最後一筆跟幀時間差超過 100 ms：內插不到，高度和確認都是 no_px4（§5 的表）
TEST_CASE("interpolation: after waiting 100 ms a frame more than 100 ms past the last PX4 sample is no_px4") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    CHECK_FALSE(link.frame(1101, 1050).height.has_value());
    CHECK_FALSE(link.tick(1149).height.has_value());
    const Results results = link.tick(1150);
    REQUIRE(results.height.has_value());
    CHECK(name(results.height->state) == "no_px4");
    CHECK_FALSE(results.height->agl.has_value());
    const Results check = link.check(1150);
    REQUIRE(check.drop_check.has_value());
    CHECK(name(check.drop_check->reason) == "no_px4");
}

// 前後兩筆的間距 > 100 ms（PX4 斷過線）：內插不到。剛好 100 ms 照常內插
TEST_CASE("interpolation: PX4 samples more than 100 ms apart around the frame are no_px4") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    SUBCASE("101 ms apart") {
        link.px4(1101, 1010);
        const Results results = link.frame(1050, 1020);
        REQUIRE(results.height.has_value());
        CHECK(name(results.height->state) == "no_px4");
        CHECK_FALSE(results.height->agl.has_value());
    }
    SUBCASE("100 ms apart") {
        link.px4(1100, 1010);
        const Results results = link.frame(1050, 1020);
        REQUIRE(results.height.has_value());
        CHECK(name(results.height->state) == "ok");
        CHECK(results.height->agl.has_value());
    }
}

// PX4 跟深度的時間差 2 秒：快 2 秒時每一幀都比緩衝早、被丟掉，連續 500 ms 沒有能用的幀；
// 慢 2 秒時每一幀都等不到後一筆
TEST_CASE("stale: PX4 time 2 s off from depth is no_px4") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    SUBCASE("PX4 ahead") {
        link.set_px4_offset(2000);
        link.run(2000, 2600);
        all_report(link, 2600, "no_px4");
    }
    SUBCASE("PX4 behind") {
        link.set_px4_offset(-2000);
        link.run(2000, 2600);
        // 高度和確認不等最新一幀：前一幀內插不到就馬上是 no_px4
        const Results tick = link.tick(2600);
        REQUIRE(tick.height.has_value());
        CHECK(name(tick.height->state) == "no_px4");
        const Results check = link.check(2600);
        REQUIRE(check.drop_check.has_value());
        CHECK(name(check.drop_check->reason) == "no_px4");
        link.tick(2700);  // 最新一幀（2600）等滿 100 ms，內插不到
        all_report(link, 2700, "no_px4");
    }
}

// §8.1：最新一幀還在等內插時推薦等它的結果，它內插不到才回 no_px4
TEST_CASE("suggest waits: when PX4 is 2 s behind, the answer comes once the newest frame fails") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.set_px4_offset(-2000);
    link.run(2000, 2600);
    CHECK_FALSE(link.suggest(2600).drop_suggestion.has_value());
    const Results results = link.tick(2700);
    REQUIRE(results.drop_suggestion.has_value());
    CHECK(name(results.drop_suggestion->reason) == "no_px4");
}

// 每一幀都被丟掉時，從第一幀算起超過 500 ms 才是 no_px4
TEST_CASE("stale: frames dropped for 500 ms are no_px4 only after that") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.set_px4_offset(2000);
    link.run(2000, 2500);
    CHECK_FALSE(link.tick(2500).height.has_value());
    const Results tick = link.tick(2501);
    REQUIRE(tick.height.has_value());
    CHECK(name(tick.height->state) == "no_px4");
}

// 過期的資料不拿來算任何結果：PX4 一次送到 sim time 2000 ms 後就停了，之後的幀雖然夾得住，
// 最後一筆超過 500 ms 時仍是 no_px4
TEST_CASE("stale: PX4 samples that cover the frame are not used once PX4 has gone stale") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    for (std::int64_t t = 1100; t <= 2000; t += 100) {
        link.px4(t, 1000);
    }
    const Results last_usable = link.frame(1500, 1500);
    REQUIRE(last_usable.height.has_value());
    CHECK(last_usable.height->agl.has_value());
    const Results results = link.frame(1501, 1501);
    REQUIRE(results.height.has_value());
    CHECK(name(results.height->state) == "no_px4");
    CHECK_FALSE(results.height->agl.has_value());
}

// 等待中的幀不會被新的幀取代（§5 第 2 步）：姿態每 10 ms 一筆、固定晚 90 ms 到，位置準時，深度 30 ms 一幀。
// 新的幀一直取代等待中的幀的話，每一幀都等不到 90 ms，永遠沒有高度
TEST_CASE("interpolation: with attitude 90 ms late there are still results") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    int heights = 0;
    // 開頭還沒有姿態時是 no_px4，從 500 ms 起算
    const auto count = [&](const Results& results, std::int64_t t) {
        if (results.height && t >= 500) {
            CHECK(name(results.height->state) == "ok");
            CHECK(results.height->agl.has_value());
            ++heights;
        }
    };
    for (std::int64_t t = 0; t <= 1000; t += 10) {
        count(link.position(t, t), t);
        if (t >= 90) {
            count(link.attitude(t - 90, t), t);
        }
        if (t % 30 == 0) {
            count(link.frame(t, t), t);
        }
        count(link.tick(t), t);
    }
    MESSAGE(heights << " heights from 500 to 1000 ms");
    CHECK(heights >= 5);
}

// §7 用收到請求「之後」的幀：請求前收到、還在等內插的幀，之後才算出來也不算
TEST_CASE("interpolation: a frame received before the check request does not count even if it is used after") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    link.frame(1050, 1050);
    const std::uint32_t before = link.last_frame_id();
    REQUIRE_FALSE(link.check(1060).drop_check.has_value());
    REQUIRE(link.position(1100, 1070).height.has_value() == false);
    REQUIRE(link.attitude(1100, 1070).height.has_value());  // 請求前的那一幀現在才算出來
    std::optional<DropCheck> result;
    for (std::int64_t t = 1100; t <= 2000 && !result; t += 100) {
        link.px4(t + 100, t);
        result = link.frame(t, t).drop_check;
    }
    REQUIRE(result.has_value());
    CHECK(result->ok);
    REQUIRE(result->frames.size() == 10);
    CHECK(result->frames.front().frame_id == before + 1);
    CHECK(result->frame_timestamp == 2000);
}

// §8.1：推薦用最新一幀，它還在等內插就等它的結果
TEST_CASE("suggest waits: the newest frame waiting for PX4 is used once it can be") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    link.frame(1050, 1050);
    CHECK_FALSE(link.suggest(1060).drop_suggestion.has_value());
    CHECK_FALSE(link.position(1100, 1070).drop_suggestion.has_value());
    const Results results = link.attitude(1100, 1070);
    REQUIRE(results.drop_suggestion.has_value());
    CHECK(results.drop_suggestion->ok);
    CHECK(results.drop_suggestion->frame_timestamp == 1050);
}

// §8.1：最新一幀內插不到就等下一個能用的幀，不會退回用更舊的幀
TEST_CASE("suggest waits: when the newest frame cannot be interpolated, the next usable frame is used") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    link.frame(1150, 1050);
    const Results failed = link.tick(1150);
    REQUIRE(failed.height.has_value());
    REQUIRE(name(failed.height->state) == "no_px4");
    CHECK_FALSE(link.suggest(1160).drop_suggestion.has_value());  // 1000 ms 那一幀能用，但比較舊
    CHECK_FALSE(link.attitude(1200, 1170).drop_suggestion.has_value());
    CHECK_FALSE(link.position(1200, 1170).drop_suggestion.has_value());
    const Results results = link.frame(1200, 1180);
    REQUIRE(results.drop_suggestion.has_value());
    CHECK(results.drop_suggestion->ok);
    CHECK(results.drop_suggestion->frame_timestamp == 1200);
}

// 一直沒有能用的幀：最後一個能用的幀之後超過 500 ms 回 no_px4，frame_timestamp 是最後收到的幀
TEST_CASE("suggest waits: no usable frame for 500 ms is no_px4") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    for (std::int64_t t = 1050; t <= 1500; t += 50) {
        link.px4(t, t);
        link.frame(t + 5000, t);  // 比 PX4 快 5 秒，等不到後一筆
        if (t == 1050) {
            CHECK_FALSE(link.suggest(t).drop_suggestion.has_value());
        }
    }
    CHECK_FALSE(link.tick(1500).drop_suggestion.has_value());
    const Results results = link.tick(1501);
    REQUIRE(results.drop_suggestion.has_value());
    CHECK_FALSE(results.drop_suggestion->ok);
    CHECK(name(results.drop_suggestion->reason) == "no_px4");
    CHECK(results.drop_suggestion->frame_timestamp == 6500);
}

// §5 的表：收幀途中有一幀內插不到，確認在那個事件回 no_px4，counts 是已收的幀
TEST_CASE("interpolation: a check answers no_px4 as soon as a frame cannot be interpolated") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    REQUIRE_FALSE(link.check(1000).drop_check.has_value());
    link.run(1100, 1300);
    link.frame(1450, 1350);  // PX4 只到 1300 ms，等 100 ms 後差 150 ms
    CHECK_FALSE(link.tick(1449).drop_check.has_value());
    const Results results = link.tick(1450);
    REQUIRE(results.drop_check.has_value());
    CHECK(name(results.drop_check->reason) == "no_px4");
    CHECK(results.drop_check->frames.size() == 3);
    CHECK(results.drop_check->counts.empty());
}

// 比緩衝還早的幀丟掉，不算進確認的 10 幀，也不會馬上變成 no_px4
TEST_CASE("interpolation: a frame older than the PX4 buffer is dropped and the check goes on") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    REQUIRE_FALSE(link.check(1000).drop_check.has_value());
    link.run(1100, 1500);
    for (std::int64_t t = 1600; t <= 1800; t += 100) {
        link.px4(t, 1505);  // PX4 跑在前面，緩衝只留 800 ms 以後的
    }
    // 比上一幀小不到 1 秒（不是 sim time 倒退），但比緩衝早
    CHECK_FALSE(link.frame(750, 1510).height.has_value());
    std::optional<DropCheck> result;
    for (std::int64_t t = 1600; t <= 2100 && !result; t += 100) {
        link.px4(t, t);
        result = link.frame(t, t).drop_check;
    }
    REQUIRE(result.has_value());
    CHECK(result->ok);
    CHECK(result->frames.size() == 10);
    CHECK(result->frame_timestamp == 2000);
}

// 推薦還在等能用的幀時又按一次：只回新的那一個
TEST_CASE("suggest waits: a second request while one waits replaces it") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    link.frame(1050, 1050);
    REQUIRE_FALSE(link.suggest(1060).drop_suggestion.has_value());
    const std::uint32_t first = link.last_request_id();
    REQUIRE_FALSE(link.suggest(1065).drop_suggestion.has_value());
    REQUIRE(link.last_request_id() == first + 1);
    link.position(1100, 1070);
    const Results results = link.attitude(1100, 1070);
    REQUIRE(results.drop_suggestion.has_value());
    CHECK(results.drop_suggestion->request_id == first + 1);
    CHECK_FALSE(link.tick(1080).drop_suggestion.has_value());
}

// 等待中的幀後面只留最新的一幀，等待中的幀處理完就接著處理它
TEST_CASE("interpolation: the newest frame behind the waiting one is used right after it") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    link.frame(1050, 1050);
    link.frame(1080, 1080);
    link.frame(1090, 1090);  // 取代 1080 ms 那一幀
    link.position(1100, 1095);
    const Results results = link.attitude(1100, 1095);
    REQUIRE(results.height.has_value());
    CHECK(results.height->agl.has_value());
    // 1090 ms 那一幀就是最新一幀，推薦馬上用它
    const Results suggestion = link.suggest(1096);
    REQUIRE(suggestion.drop_suggestion.has_value());
    CHECK(suggestion.drop_suggestion->ok);
    CHECK(suggestion.drop_suggestion->frame_timestamp == 1090);
}

// 一幀內插不到之後，下一幀在 tick 時（等滿 100 ms、直接用最後一筆）能用了：那個 tick 就回高度
TEST_CASE("interpolation: after a frame that cannot be interpolated, the next usable one has a height again") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    link.frame(1150, 1050);
    const Results failed = link.tick(1150);
    REQUIRE(failed.height.has_value());
    REQUIRE(name(failed.height->state) == "no_px4");
    link.px4(1200, 1160);
    link.frame(1250, 1170);
    const Results results = link.tick(1270);
    REQUIRE(results.height.has_value());
    CHECK(name(results.height->state) == "ok");
    CHECK(results.height->agl.has_value());
    CHECK_FALSE(link.tick(1280).height.has_value());
}

// 過期中斷的確認不加入排除清單；資料恢復後高度、推薦、確認都恢復正常
TEST_CASE("stale: everything works again once the data comes back") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    REQUIRE_FALSE(link.check(1000).drop_check.has_value());
    std::string reason;
    std::optional<DropCheck> stale;
    SUBCASE("depth stops") {
        stale = link.run(1100, 1600, false);
        reason = "no_depth";
    }
    SUBCASE("PX4 stops") {
        stale = link.run(1100, 1600, true, false);
        reason = "no_px4";
    }
    SUBCASE("PX4 2 s ahead") {
        link.set_px4_offset(2000);
        stale = link.run(1100, 1600);
        reason = "no_px4";
        link.set_px4_offset(0);
    }
    REQUIRE(stale.has_value());
    CHECK(name(stale->reason) == reason);
    const Results tick = link.tick(1601);
    REQUIRE(tick.height.has_value());
    CHECK(name(tick.height->state) == reason);

    link.run(1700, 1800);
    CHECK_FALSE(link.tick(1800).height.has_value());
    const Results suggestion = link.suggest(1800);
    REQUIRE(suggestion.drop_suggestion.has_value());
    REQUIRE(suggestion.drop_suggestion->ok);
    CHECK(suggestion.drop_suggestion->point->forward_m == 0.0);  // 中斷的確認沒有排除正下方
    CHECK(suggestion.drop_suggestion->point->right_m == 0.0);
    REQUIRE_FALSE(link.check(1800).drop_check.has_value());
    std::optional<DropCheck> result;
    for (std::int64_t t = 1900; t <= 2800 && !result; t += 100) {
        link.px4(t, t);
        result = link.frame(t, t).drop_check;
    }
    REQUIRE(result.has_value());
    CHECK(result->ok);
}

// 前一個確認已經該回了（過期或到期），在下一個事件之前收到新的確認：前一個的結果不能被蓋掉
TEST_CASE("stale: a new check right after the old one is due still answers the old one") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    std::uint32_t first = 0;
    std::string reason;
    SUBCASE("data went stale") {
        link.run(0, 200);
        link.check(200);
        first = link.last_request_id();
        const Results second = link.check(750);
        REQUIRE(second.drop_check.has_value());
        CHECK(second.drop_check->request_id == first);
        reason = name(second.drop_check->reason);
        // 新的確認在下一個事件回
        const Results next = link.tick(760);
        REQUIRE(next.drop_check.has_value());
        CHECK(next.drop_check->request_id == first + 1);
        CHECK(name(next.drop_check->reason) == "no_depth");
    }
    SUBCASE("deadline passed while a frame waits for PX4") {
        link.run(0, 1000);
        link.check(1000);
        first = link.last_request_id();
        link.run(1200, 2400, true, true, 200);  // 1.5 秒內只有 7 幀
        link.frame(2450, 2450);                 // 等 PX4 的後一筆
        const Results second = link.check(2550);
        REQUIRE(second.drop_check.has_value());
        CHECK(second.drop_check->request_id == first);
        reason = name(second.drop_check->reason);
    }
    CHECK(reason == "no_depth");
}

// 深度停了超過 500 ms 又恢復，PX4 一直正常：恢復後第一幀在等 PX4 的後一筆時是在等，不是 no_px4
TEST_CASE("stale: after depth comes back, the first frame waiting for PX4 is waited for") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    link.run(1100, 3000, false);  // 深度停在 1000 ms，PX4 照常
    CHECK_FALSE(link.frame(3010, 3010).height.has_value());
    CHECK_FALSE(link.tick(3015).height.has_value());
    CHECK_FALSE(link.suggest(3015).drop_suggestion.has_value());
    link.attitude(3100, 3050);
    const Results results = link.position(3100, 3050);
    REQUIRE(results.height.has_value());
    CHECK(name(results.height->state) == "ok");
    REQUIRE(results.drop_suggestion.has_value());
    CHECK(results.drop_suggestion->ok);
}

// 過期的資料不拿來算任何結果：等內插的幀到它的後一筆 PX4 才到時已經超過 500 ms，深度過期了
TEST_CASE("stale: a waiting frame resolved after depth has gone stale gives no height") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    link.frame(1050, 1050);  // 等 PX4 的後一筆
    link.attitude(1100, 1100);
    const Results results = link.position(1100, 1560);
    REQUIRE(results.height.has_value());
    CHECK(name(results.height->state) == "no_depth");
    CHECK_FALSE(results.height->agl.has_value());
}

// 連續沒有能用的幀從最後一個能用的幀「收到」時算起，不是從它等完內插、算出高度時
TEST_CASE("stale: no usable frame for 500 ms counts from when the last usable frame arrived") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    link.frame(1050, 1050);  // PX4 只到 1000 ms，等滿 100 ms 後用最後一筆（差 50 ms）
    const Results usable = link.tick(1150);
    REQUIRE(usable.height.has_value());
    REQUIRE(name(usable.height->state) == "ok");
    // 之後 PX4 的時間快 1.5 秒，每一幀都比緩衝早、被丟掉，但深度和 PX4 都沒過期
    link.set_px4_offset(1500);
    link.run(1200, 1550, true, true, 50);
    const Results tick = link.tick(1551);
    REQUIRE(tick.height.has_value());
    CHECK(name(tick.height->state) == "no_px4");
}

// 深度停了不到 500 ms（沒過期）又恢復，PX4 一直正常：恢復的幀在等 PX4 的後一筆時是在等，
// 沒收到幀不算「沒有能用的幀」
TEST_CASE("stale: after a depth pause under 500 ms, the frame waiting for PX4 is waited for") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    link.run(1100, 1400, false);  // 深度停在 1000 ms，PX4 照常
    CHECK_FALSE(link.frame(1450, 1450).height.has_value());
    CHECK_FALSE(link.tick(1501).height.has_value());
    CHECK_FALSE(link.suggest(1501).drop_suggestion.has_value());
    link.attitude(1500, 1505);
    const Results results = link.position(1500, 1505);
    REQUIRE(results.height.has_value());
    CHECK(name(results.height->state) == "ok");
    REQUIRE(results.drop_suggestion.has_value());
    CHECK(results.drop_suggestion->ok);
}

// PX4 的時間一直快 2 秒，每一幀都被丟掉；深度停超過 500 ms 再恢復，恢復的幀也被丟掉時馬上是 no_px4，
// 不從恢復的那一幀重新算 500 ms
TEST_CASE("stale: frames still dropped after a depth gap are no_px4 at once") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.set_px4_offset(2000);
    link.run(2000, 2600);
    link.run(2700, 3200, false);  // 深度停在 2600 ms
    link.frame(3210, 3210);
    const Results tick = link.tick(3215);
    REQUIRE(tick.height.has_value());
    CHECK(name(tick.height->state) == "no_px4");
}

// 深度停之前最後一幀內插不到；停超過 500 ms 再恢復時，恢復的幀在等 PX4 就是在等，
// 停之前的失敗不算到恢復之後
TEST_CASE("stale: a failed frame before a depth gap does not carry over after depth comes back") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    link.frame(1150, 1050);  // PX4 只到 1000 ms，差 150 ms 內插不到
    const Results failed = link.tick(1150);
    REQUIRE(failed.height.has_value());
    REQUIRE(name(failed.height->state) == "no_px4");
    link.run(1100, 3000, false);  // 深度停在 1050 ms，PX4 照常
    CHECK_FALSE(link.frame(3010, 3010).height.has_value());
    CHECK_FALSE(link.tick(3015).height.has_value());
    CHECK_FALSE(link.check(3015).drop_check.has_value());
    CHECK_FALSE(link.suggest(3015).drop_suggestion.has_value());
    link.attitude(3100, 3050);
    const Results results = link.position(3100, 3050);
    REQUIRE(results.height.has_value());
    CHECK(name(results.height->state) == "ok");
    REQUIRE(results.drop_suggestion.has_value());
    CHECK(results.drop_suggestion->ok);
}

// 等內插的幀到處理時深度已經過期、也內插不到：兩個都成立時是 no_depth（§5）
TEST_CASE("stale: a waiting frame that cannot be interpolated after depth has gone stale is no_depth") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    link.frame(1050, 1050);  // 等 PX4 的後一筆
    const Results results = link.attitude(1200, 1600);  // 跟前一筆差 200 ms，內插不到
    REQUIRE(results.height.has_value());
    CHECK(name(results.height->state) == "no_depth");
}

// 判成不能用的幀之後又有能用的幀：之前的不能用不再算。之後深度停了不到 500 ms，恢復的幀在等 PX4 就是在等
TEST_CASE("stale: a usable frame clears earlier unusable ones") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    link.frame(1150, 1050);  // PX4 只到 1000 ms，差 150 ms 內插不到
    link.px4(1150, 1150);
    const Results failed = link.tick(1150);
    REQUIRE(failed.height.has_value());
    REQUIRE(name(failed.height->state) == "no_px4");
    link.px4(1200, 1200);
    const Results usable = link.frame(1200, 1200);
    REQUIRE(usable.height.has_value());
    REQUIRE(name(usable.height->state) == "ok");
    link.run(1300, 1600, false);  // 深度停在 1200 ms，PX4 照常
    link.frame(1650, 1650);       // 等 PX4 的後一筆
    CHECK_FALSE(link.tick(1701).height.has_value());
}

// §8.1：請求時的最新一幀還在等內插就等它的結果。之前有一幀被丟掉、深度又停了一陣子，
// 離最後一個能用的幀超過 500 ms 時也一樣
TEST_CASE("suggest waits: the newest frame waiting for PX4 is waited for even after 500 ms without a usable frame") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    link.run(1100, 1400, false);  // 深度停在 1000 ms，PX4 照常
    link.frame(300, 1410);        // 亂序的舊幀，比 PX4 緩衝早，丟掉
    link.px4(1500, 1500);
    link.frame(1510, 1510);  // 等 PX4 的後一筆
    CHECK_FALSE(link.suggest(1511).drop_suggestion.has_value());
    link.attitude(1600, 1560);
    const Results results = link.position(1600, 1560);
    REQUIRE(results.drop_suggestion.has_value());
    CHECK(results.drop_suggestion->ok);
    CHECK(results.drop_suggestion->frame_timestamp == 1510);
}

// 同上，請求時的最新一幀排在等待中的幀後面：也等它
TEST_CASE("suggest waits: the newest frame queued behind a waiting one is waited for too") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    link.run(1100, 1400, false);  // 深度停在 1000 ms，PX4 照常
    link.frame(300, 1410);        // 亂序的舊幀，比 PX4 緩衝早，丟掉
    link.px4(1500, 1500);
    link.frame(1505, 1505);  // 等 PX4 的後一筆
    link.frame(1508, 1508);  // 排在它後面
    CHECK_FALSE(link.suggest(1511).drop_suggestion.has_value());
    link.attitude(1600, 1560);
    const Results results = link.position(1600, 1560);
    REQUIRE(results.drop_suggestion.has_value());
    CHECK(results.drop_suggestion->ok);
    CHECK(results.drop_suggestion->frame_timestamp == 1508);
}

// 同上，請求時的最新一幀還沒判出來就被更新的幀擠出排隊：等擠掉它的那一幀
TEST_CASE("suggest waits: when the queued newest frame is replaced, the replacing frame is waited for") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    link.run(1100, 1400, false);  // 深度停在 1000 ms，PX4 照常
    link.frame(300, 1410);        // 亂序的舊幀，比 PX4 緩衝早，丟掉
    link.px4(1500, 1500);
    link.frame(1505, 1505);  // 等 PX4 的後一筆
    link.frame(1508, 1508);  // 排在它後面
    CHECK_FALSE(link.suggest(1511).drop_suggestion.has_value());
    CHECK_FALSE(link.frame(1540, 1540).drop_suggestion.has_value());  // 把 1508 擠掉
    link.attitude(1600, 1560);
    const Results results = link.position(1600, 1560);
    REQUIRE(results.drop_suggestion.has_value());
    CHECK(results.drop_suggestion->ok);
    CHECK(results.drop_suggestion->frame_timestamp == 1540);
}

// 等待中的幀到期的那個事件剛好收到新幀：排在後面的請求時那一幀先判，不被新幀擠掉
TEST_CASE("suggest waits: the queued newest frame is judged before a frame arriving at the waiting frame's deadline") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    link.run(1100, 1400, false);  // 深度停在 1000 ms，PX4 照常
    link.frame(300, 1410);        // 亂序的舊幀，比 PX4 緩衝早，丟掉
    link.px4(1500, 1500);
    link.frame(1505, 1505);  // 等 PX4 的後一筆
    link.frame(1508, 1508);  // 排在它後面
    CHECK_FALSE(link.suggest(1511).drop_suggestion.has_value());
    CHECK_FALSE(link.frame(1600, 1605).drop_suggestion.has_value());  // 1505 到期，1508 接著等
    link.attitude(1550, 1606);
    const Results results = link.position(1550, 1606);  // 夾得住 1508，1600 還要等
    REQUIRE(results.drop_suggestion.has_value());
    CHECK(results.drop_suggestion->ok);
    CHECK(results.drop_suggestion->frame_timestamp == 1508);
}

// 請求時的最新一幀在等內插、後面排的幀被更新的擠掉：推薦還是用請求時的那一幀，不改等更新的
TEST_CASE("suggest waits: frames replaced behind the requested one do not move the wait") {
    const Config config = load_config(kConfigPath);
    Link link(config);
    link.run(0, 1000);
    link.frame(1050, 1050);  // 等 PX4 的後一筆
    CHECK_FALSE(link.suggest(1051).drop_suggestion.has_value());
    link.frame(1060, 1060);  // 排在後面
    link.frame(1070, 1070);  // 把 1060 擠掉
    link.attitude(1065, 1080);
    const Results results = link.position(1065, 1080);  // 夾得住 1050，1070 還要等
    REQUIRE(results.drop_suggestion.has_value());
    CHECK(results.drop_suggestion->ok);
    CHECK(results.drop_suggestion->frame_timestamp == 1050);
}
