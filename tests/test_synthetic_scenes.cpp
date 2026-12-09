#include <doctest/doctest.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "core/config.h"
#include "core/decision_core.h"
#include "synthetic/scenes.h"
#include "test_support.h"

using namespace dev_board;
using namespace test_support;

namespace {

constexpr const char* kConfigPath = "config/dev_board.json";

Now at(int ms) { return Now{} + std::chrono::milliseconds(ms); }

// 確認的結果：從循環的第 phase 幀開始收 drop_check.frames 幀（回放程式送的深度幀，開發板按「確認」的時間點不固定）。
// 做法跟 test_drop_check 一樣：PX4 每 100 ms 一筆停在場景的 pose，先一幀再按「確認」
std::optional<DropCheck> check_from(const Config& config, const std::string& name, std::size_t phase) {
    const std::optional<synthetic::NamedScene> scene = synthetic::find_scene(name, config.camera);
    REQUIRE(scene.has_value());
    std::vector<std::vector<std::uint16_t>> depths;
    for (const synthetic::SceneVariant& variant : scene->variants) {
        depths.push_back(synthetic::synthesize_depth(variant.scene, config.camera, scene->pose, variant.options));
    }
    const auto frame = [&](std::uint32_t id) {
        const std::size_t index = scene->cycle[(phase + id) % scene->cycle.size()];
        return DepthFrame{id, 100u * id, config.camera.depth.width, config.camera.depth.height, depths[index]};
    };
    DecisionCore core(config);
    for (std::uint32_t t = 0; t <= 1000; t += 100) {
        core.on_attitude({t, scene->pose.roll, scene->pose.pitch, scene->pose.yaw}, at(0));
        core.on_position({t, scene->pose.north_m, scene->pose.east_m, scene->pose.down_m, 0.0, 0.0}, at(0));
    }
    core.on_depth(frame(0), at(0));
    core.on_check_request({1}, at(0));
    std::optional<DropCheck> result;
    for (std::uint32_t id = 1; id <= static_cast<std::uint32_t>(config.drop_check.frames); ++id) {
        result = core.on_depth(frame(id), at(30 * static_cast<int>(id))).drop_check;
    }
    return result;
}

std::size_t cycle_length(const Config& config, const std::string& name) {
    const std::optional<synthetic::NamedScene> scene = synthetic::find_scene(name, config.camera);
    REQUIRE(scene.has_value());
    return scene->cycle.size();
}

}  // namespace

TEST_CASE("scenes: every name in manual-tests 2.3-2.21 exists, unknown names do not") {
    const Config config = load_config(kConfigPath);
    CHECK(synthetic::scene_names() ==
          std::vector<std::string>{"flat-3m", "flat-7.5m", "zone-2x2-invalid", "zone-row-invalid",
                                   "zone-4-cells-invalid", "zone-all-invalid", "check-8ok-2hole", "check-7ok-3hole",
                                   "check-4ok-3hole-3slope"});
    for (const std::string& name : synthetic::scene_names()) {
        CAPTURE(name);
        CHECK(synthetic::find_scene(name, config.camera).has_value());
    }
    CHECK_FALSE(synthetic::find_scene("flat-4m", config.camera).has_value());
    CHECK_FALSE(synthetic::find_scene("", config.camera).has_value());
}

// 平地：2.2、2.5 用 3 m，2.3、2.4 用 7.5 m。drop_max_height 是 5 m（§7），3 m 合格、7.5 m too_high
TEST_CASE("scenes: flat ground at 3 m and 7.5 m") {
    const Config config = load_config(kConfigPath);
    SUBCASE("3 m") {
        CHECK(synthetic::find_scene("flat-3m", config.camera)->pose.down_m == -3.0);
        const std::optional<DropCheck> result = check_from(config, "flat-3m", 0);
        REQUIRE(result.has_value());
        CHECK(result->ok);
    }
    SUBCASE("7.5 m") {
        CHECK(synthetic::find_scene("flat-7.5m", config.camera)->pose.down_m == -7.5);
        const std::optional<DropCheck> result = check_from(config, "flat-7.5m", 0);
        REQUIRE(result.has_value());
        CHECK(name(result->reason) == "too_high");
    }
}

// manual-tests 2.15～2.18：3 m 平地，Z 內的像素改成 0。每一幀都一樣，所以只有一種幀
TEST_CASE("scenes: pixels set to 0 inside Z") {
    const Config config = load_config(kConfigPath);
    std::string scene_name;
    std::string expected;
    SUBCASE("2x2 cells") {
        scene_name = "zone-2x2-invalid";
        expected = "hole";
    }
    SUBCASE("a row of 4 cells running out of the ring") {
        scene_name = "zone-row-invalid";
        expected = "hole";
    }
    SUBCASE("4 separate cells") {
        scene_name = "zone-4-cells-invalid";
        expected = "invalid_depth";
    }
    SUBCASE("all of Z") {
        scene_name = "zone-all-invalid";
        expected = "invalid_depth";
    }
    CAPTURE(scene_name);
    CHECK(synthetic::find_scene(scene_name, config.camera)->pose.down_m == -3.0);
    const std::optional<DropCheck> result = check_from(config, scene_name, 0);
    REQUIRE(result.has_value());
    CHECK_FALSE(result->ok);
    CHECK(name(result->reason) == expected);
}

// manual-tests 2.19～2.21：確認的 10 幀。min_pass 是 8（§7）。循環的 10 幀不管從哪一幀開始收，
// 數量都一樣，所以 10 個起點都要得到同一個結果
TEST_CASE("scenes: the 10 frames of a drop check, from any starting frame") {
    const Config config = load_config(kConfigPath);
    std::string scene_name;
    bool ok = false;
    std::string reason;
    std::map<CheckReason, int> counts;
    int hole_frames = 0;
    int slope_frames = 0;
    SUBCASE("8 pass and 2 hole is ok") {
        scene_name = "check-8ok-2hole";
        ok = true;
        reason = "ok";
        counts = {};  // 合格時 counts 是空的（§9.2、decision_core.h）
        hole_frames = 2;
    }
    SUBCASE("7 pass and 3 hole is hole") {
        scene_name = "check-7ok-3hole";
        reason = "hole";
        counts = {{CheckReason::hole, 3}};
        hole_frames = 3;
    }
    // 3 個 hole 和 3 個 slope 平手，hole 在 §7 的順序比較前面
    SUBCASE("4 pass, 3 hole and 3 slope is hole") {
        scene_name = "check-4ok-3hole-3slope";
        reason = "hole";
        counts = {{CheckReason::hole, 3}, {CheckReason::slope, 3}};
        hole_frames = 3;
        slope_frames = 3;
    }
    CAPTURE(scene_name);
    REQUIRE(cycle_length(config, scene_name) == 10);
    for (std::size_t phase = 0; phase < 10; ++phase) {
        CAPTURE(phase);
        const std::optional<DropCheck> result = check_from(config, scene_name, phase);
        REQUIRE(result.has_value());
        CHECK(result->ok == ok);
        CHECK(name(result->reason) == reason);
        CHECK(result->counts == counts);
        // 合格時 counts 是空的，另外看每一幀自己的結果，才分得出 8 合格 2 hole 跟 10 合格
        const auto holes = std::count_if(result->frames.begin(), result->frames.end(),
                                         [](const FrameCheck& frame) { return frame.reason == CheckReason::hole; });
        const auto slopes = std::count_if(result->frames.begin(), result->frames.end(),
                                          [](const FrameCheck& frame) { return frame.reason == CheckReason::slope; });
        CHECK(holes == hole_frames);
        CHECK(slopes == slope_frames);
    }
}

namespace {

// 水平座標系（x 往前、y 往右，公尺）的長方形：x0 ≤ x < x1、y0 ≤ y < y1
struct GroundRect {
    double x0;
    double x1;
    double y0;
    double y1;
};

// 逐像素檢查：水平、t_cam = 0、離平地 3 m 時像素 (u, v) 的中心對到地面 x = −h·(v + 0.5 − cy)/fy、
// y = h·(u + 0.5 − cx)/fx。中心落在 rects 裡的像素是 0，其他的是平地的 3000 mm
void check_zeroed_pixels(const Config& config, const std::string& name, const std::vector<GroundRect>& rects) {
    CAPTURE(name);
    const std::optional<synthetic::NamedScene> scene = synthetic::find_scene(name, config.camera);
    REQUIRE(scene.has_value());
    REQUIRE(scene->variants.size() == 1);
    const std::vector<std::uint16_t> depth =
        synthetic::synthesize_depth(scene->variants[0].scene, config.camera, scene->pose, scene->variants[0].options);
    const Intrinsics& k = config.camera.depth;
    int wrong = 0;
    for (int v = 0; v < k.height; ++v) {
        for (int u = 0; u < k.width; ++u) {
            const double x = -3.0 * (v + 0.5 - k.cy) / k.fy;
            const double y = 3.0 * (u + 0.5 - k.cx) / k.fx;
            const bool zeroed = std::any_of(rects.begin(), rects.end(), [&](const GroundRect& r) {
                return r.x0 <= x && x < r.x1 && r.y0 <= y && y < r.y1;
            });
            const std::uint16_t expected = zeroed ? 0 : 3000;
            wrong += depth[static_cast<std::size_t>(v * k.width + u)] == expected ? 0 : 1;
        }
    }
    CHECK(wrong == 0);
}

}  // namespace

// manual-tests 2.15～2.18 的範圍：Z 是 ±0.5 m（0.25 m 一格，§6），外圈到 ±1.25 m
TEST_CASE("scenes: the pixels set to 0 are where manual-tests says") {
    const Config config = load_config(kConfigPath);
    check_zeroed_pixels(config, "zone-2x2-invalid", {{0.0, 0.5, 0.0, 0.5}});
    check_zeroed_pixels(config, "zone-row-invalid", {{0.0, 0.25, 0.0, 1.5}});
    check_zeroed_pixels(config, "zone-4-cells-invalid",
                        {{-0.5, -0.25, -0.5, -0.25}, {-0.5, -0.25, 0.25, 0.5}, {0.25, 0.5, -0.5, -0.25}, {0.25, 0.5, 0.25, 0.5}});
    check_zeroed_pixels(config, "zone-all-invalid", {{-0.5, 0.5, -0.5, 0.5}});
}
