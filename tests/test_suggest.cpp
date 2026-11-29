#include <doctest/doctest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "core/config.h"
#include "core/decision_core.h"
#include "synthetic/synthetic_depth.h"

using namespace dev_board;
using synthetic::Pose;
using synthetic::Scene;

namespace {

constexpr const char* kConfigPath = "config/dev_board.json";
constexpr double kDegree = 3.14159265358979323846 / 180.0;

Now at(int ms) { return Now{} + std::chrono::milliseconds(ms); }

Pose hover(double height_m) {
    Pose pose;
    pose.down_m = -height_m;
    return pose;
}

// 一幀的推薦和同一幀的高度
struct Suggested {
    DropSuggestion suggestion;
    std::optional<Height> height;
};

// PX4 停在 pose（sim time 0 和 1000 ms），送一幀 sim time 500 ms 的深度，再按「推薦」
Suggested suggest(const Config& config, const Pose& pose, const std::vector<std::uint16_t>& depth) {
    DecisionCore core(config);
    for (const std::uint32_t t : {0u, 1000u}) {
        core.on_attitude({t, pose.roll, pose.pitch, pose.yaw}, at(0));
        core.on_position({t, pose.north_m, pose.east_m, pose.down_m, 0.0, 0.0}, at(0));
    }
    const Results frame = core.on_depth({1, 500, config.camera.depth.width, config.camera.depth.height, depth}, at(10));
    const Results results = core.on_suggest_request({4}, at(20));
    REQUIRE(results.drop_suggestion.has_value());
    CHECK(results.drop_suggestion->request_id == 4);
    return {*results.drop_suggestion, frame.height};
}

Suggested suggest(const Config& config, const Scene& scene, const Pose& pose, const synthetic::Options& options = {}) {
    return suggest(config, pose, synthetic::synthesize_depth(scene, config.camera, pose, options));
}

}  // namespace

TEST_CASE("suggest: flat level ground 7.5 m below suggests the point right below") {
    const Config config = load_config(kConfigPath);
    const DropSuggestion result = suggest(config, {}, hover(7.5)).suggestion;
    CHECK(result.ok);
    CHECK(result.frame_timestamp == std::optional<std::uint64_t>(500));
    CHECK_FALSE(result.reason.has_value());
    CHECK(result.counts.empty());
    REQUIRE(result.point.has_value());
    CHECK(result.point->forward_m == 0.0);
    CHECK(result.point->right_m == 0.0);
    CHECK(std::abs(result.point->depth_m - 7.5) < 0.005);
}

namespace {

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

const std::map<SuggestReason, int> kNoCounts{{SuggestReason::too_high, 0},
                                             {SuggestReason::invalid_depth, 0},
                                             {SuggestReason::terrain, 0},
                                             {SuggestReason::excluded, 0}};

// 找不到時沒有位置欄位
void check_not_found(const DropSuggestion& result) {
    CHECK_FALSE(result.ok);
    CHECK_FALSE(result.point.has_value());
    CHECK(result.counts.size() == 4);
}

}  // namespace

// §8.2：前置檢查不成立時沒有搜尋，counts 全部是 0
TEST_CASE("suggest: tilted more than the limit is tilted, and agl still has a value") {
    const Config config = load_config(kConfigPath);
    Pose pose = hover(7.5);
    pose.roll = 6.0 * kDegree;
    const Suggested result = suggest(config, {}, pose);
    CHECK(name(result.suggestion.reason) == "tilted");
    check_not_found(result.suggestion);
    CHECK(result.suggestion.counts == kNoCounts);
    CHECK(result.suggestion.places.empty());
    REQUIRE(result.height.has_value());
    CHECK(result.height->agl.has_value());
}

TEST_CASE("suggest: too low to fit Z and the ring in view is too_low") {
    const Config config = load_config(kConfigPath);
    // vfov 約 70.8°：2·h·tan(vfov/2) < Zw + 2r = 2.5 m 時 h < 1.756 m
    SUBCASE("1.7 m is too_low") {
        const DropSuggestion result = suggest(config, {}, hover(1.7)).suggestion;
        CHECK(name(result.reason) == "too_low");
        check_not_found(result);
        CHECK(result.counts == kNoCounts);
    }
    SUBCASE("2.5 m finds a point") { CHECK(suggest(config, {}, hover(2.5)).suggestion.ok); }
}

TEST_CASE("suggest: ground farther than the maximum distance") {
    const Config config = load_config(kConfigPath);
    for (const double height : {12.0, 18.0}) {
        CAPTURE(height);
        const Suggested result = suggest(config, {}, hover(height));
        CHECK(name(result.suggestion.reason) == "too_high");
        check_not_found(result.suggestion);
        CHECK(result.suggestion.counts.at(SuggestReason::too_high) > 0);
        CHECK(result.suggestion.counts.at(SuggestReason::too_high) ==
              static_cast<int>(result.suggestion.places.size()));
        REQUIRE(result.height.has_value());
        CHECK(result.height->agl.has_value());
    }
}

// 25 m 超過 far_m，整幀都是無效像素：所有位置都被跳過，四個原因都是 0 時回 invalid_depth（§8.6）
TEST_CASE("suggest: ground beyond the camera's range is invalid_depth with no agl") {
    const Config config = load_config(kConfigPath);
    const Suggested result = suggest(config, {}, hover(25.0));
    CHECK(name(result.suggestion.reason) == "invalid_depth");
    check_not_found(result.suggestion);
    CHECK(result.suggestion.counts == kNoCounts);
    REQUIRE(result.height.has_value());
    CHECK_FALSE(result.height->agl.has_value());
}

TEST_CASE("suggest: without depth or PX4 data") {
    const Config config = load_config(kConfigPath);
    const std::vector<std::uint16_t> flat = synthetic::synthesize_depth({}, config.camera, hover(7.5));
    DecisionCore core(config);
    std::string expected;
    std::optional<std::uint64_t> timestamp;
    SUBCASE("nothing yet is no_depth without a frame_timestamp") { expected = "no_depth"; }
    SUBCASE("only PX4 is no_depth") {
        core.on_attitude({0, 0.0, 0.0, 0.0}, at(0));
        core.on_position({0, 0.0, 0.0, -7.5, 0.0, 0.0}, at(0));
        expected = "no_depth";
    }
    SUBCASE("only depth is no_px4") {
        core.on_depth({1, 300, config.camera.depth.width, config.camera.depth.height, flat}, at(0));
        expected = "no_px4";
        timestamp = 300;
    }
    // §5：推薦要先等內插，最多 500 ms（08）；現在不等
    SUBCASE("the newest frame cannot be interpolated is no_px4") {
        core.on_attitude({0, 0.0, 0.0, 0.0}, at(0));
        core.on_position({0, 0.0, 0.0, -7.5, 0.0, 0.0}, at(0));
        core.on_depth({1, 0, config.camera.depth.width, config.camera.depth.height, flat}, at(0));
        core.on_depth({2, 300, config.camera.depth.width, config.camera.depth.height, flat}, at(0));
        expected = "no_px4";
        timestamp = 300;
    }
    const Results results = core.on_suggest_request({3}, at(10));
    REQUIRE(results.drop_suggestion.has_value());
    CHECK(results.drop_suggestion->request_id == 3);
    CHECK(name(results.drop_suggestion->reason) == expected);
    CHECK(results.drop_suggestion->frame_timestamp == timestamp);
    check_not_found(*results.drop_suggestion);
    CHECK(results.drop_suggestion->counts == kNoCounts);
}

// Q2：誤擋只算外圈外面一格也都有點的位置
TEST_CASE("suggest: flat ground 7.5 m below blocks 5% or fewer of the fully seen places") {
    const Config config = load_config(kConfigPath);
    for (const double roll_deg : {0.0, 3.0, 4.9}) {
        for (const double noise : {0.0, 0.02}) {
            CAPTURE(roll_deg);
            CAPTURE(noise);
            Pose pose = hover(7.5);
            pose.roll = roll_deg * kDegree;
            synthetic::Options options;
            options.noise_stddev_m = noise;
            options.seed = 11;
            const DropSuggestion result = suggest(config, {}, pose, options).suggestion;
            CHECK(result.ok);
            int seen = 0;
            int blocked = 0;
            for (const PlaceCheck& place : result.places) {
                if (place.outer_seen) {
                    ++seen;
                    blocked += place.reason ? 1 : 0;
                }
            }
            MESSAGE("roll " << roll_deg << ", noise " << noise << ": blocked " << blocked << " of " << seen);
            CHECK(seen > 1000);
            CHECK(blocked * 20 <= seen);
        }
    }
}

namespace {

using Vec3 = std::array<double, 3>;

// R = Ry(pitch)·Rx(roll)，機身 FRD → 水平座標系（§5 第 5 步），寫成矩陣
struct Rotation {
    double m[3][3];

    explicit Rotation(const Pose& pose) {
        const double cr = std::cos(pose.roll), sr = std::sin(pose.roll);
        const double cp = std::cos(pose.pitch), sp = std::sin(pose.pitch);
        const double rx[3][3] = {{1, 0, 0}, {0, cr, -sr}, {0, sr, cr}};
        const double ry[3][3] = {{cp, 0, sp}, {0, 1, 0}, {-sp, 0, cp}};
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                m[i][j] = 0;
                for (int k = 0; k < 3; ++k) {
                    m[i][j] += ry[i][k] * rx[k][j];
                }
            }
        }
    }
    Vec3 operator*(const Vec3& v) const {
        return {m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2], m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
                m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2]};
    }
    Vec3 transposed_times(const Vec3& v) const {
        return {m[0][0] * v[0] + m[1][0] * v[1] + m[2][0] * v[2], m[0][1] * v[0] + m[1][1] * v[1] + m[2][1] * v[2],
                m[0][2] * v[0] + m[1][2] * v[1] + m[2][2] * v[2]};
    }
};

// 相機（內參 k）的像素 (u, v) 中心的射線打到 down = 0 的平地，水平座標系的落點 (x, y)。yaw = 0、機身在 (0, 0)
std::pair<double, double> ground_hit(const Config& config, const Pose& pose, const Intrinsics& k, double u, double v) {
    const Rotation r(pose);
    const Vec3 o = r * config.camera.t_cam;
    const double xc = (u + 0.5 - k.cx) / k.fx;
    const double yc = (v + 0.5 - k.cy) / k.fy;
    const Vec3 d = r * Vec3{-yc, xc, 1.0};
    const double camera_height = -pose.down_m - o[2];
    const double t = camera_height / d[2];
    return {o[0] + t * d[0], o[1] + t * d[1]};
}

// 測試自己用幾何算的搜尋位置：每個降採樣像素中心的射線打到平地，Z＋外圈的格子都有像素落進來的位置。
// 落點離格線 margin_m 以內的像素可能算到旁邊那格，受它影響的位置不比較
struct ExpectedPlaces {
    std::set<std::pair<int, int>> searched;
    std::set<std::pair<int, int>> skipped;
    std::set<std::pair<int, int>> outer_seen;   // 搜尋到，外圈外面一格也都有點
    std::set<std::pair<int, int>> outer_unseen;  // 搜尋到，外圈外面一格有 0 個點的格子
};

ExpectedPlaces expected_places(const Config& config, const Pose& pose, double margin_m) {
    const Intrinsics& k = config.camera.depth;
    const double s = config.grid.cell_size_m;
    std::map<std::pair<int, int>, int> sure;
    std::map<std::pair<int, int>, int> maybe;
    for (int v = 0; v < k.height; ++v) {
        for (int u = 0; u < k.width; ++u) {
            const auto [x, y] = ground_hit(config, pose, k, u, v);
            const auto near = [&](double c) { return std::abs(c / s - std::round(c / s)) * s < margin_m; };
            const int ix = static_cast<int>(std::floor(x / s));
            const int iy = static_cast<int>(std::floor(y / s));
            if (!near(x) && !near(y)) {
                ++sure[{ix, iy}];
                continue;
            }
            for (const int cx : {static_cast<int>(std::floor((x - margin_m) / s)), static_cast<int>(std::floor((x + margin_m) / s))}) {
                for (const int cy : {static_cast<int>(std::floor((y - margin_m) / s)), static_cast<int>(std::floor((y + margin_m) / s))}) {
                    ++maybe[{cx, cy}];
                }
            }
        }
    }
    const int zr = config.zone.width_cells / 2 + config.zone.ring_cells;
    ExpectedPlaces result;
    for (int cx = -80; cx <= 80; ++cx) {
        for (int cy = -80; cy <= 80; ++cy) {
            // 格子 [x0, x1) × [y0, y1)：每格都一定有點、有一格一定是 0 個點
            const auto look = [&](int x0, int x1, int y0, int y1) {
                bool all_sure = true;
                bool some_empty = false;
                for (int ix = x0; ix < x1; ++ix) {
                    for (int iy = y0; iy < y1; ++iy) {
                        const int n_sure = sure.count({ix, iy}) ? sure.at({ix, iy}) : 0;
                        const int n_maybe = maybe.count({ix, iy}) ? maybe.at({ix, iy}) : 0;
                        all_sure = all_sure && n_sure > 0;
                        some_empty = some_empty || n_sure + n_maybe == 0;
                    }
                }
                return std::make_pair(all_sure, some_empty);
            };
            const auto [all_sure, some_empty] = look(cx - zr, cx + zr, cy - zr, cy + zr);
            if (all_sure) {
                result.searched.emplace(cx, cy);
                const auto [outer_sure, outer_empty] = look(cx - zr - 1, cx + zr + 1, cy - zr - 1, cy + zr + 1);
                if (outer_sure) {
                    result.outer_seen.emplace(cx, cy);
                } else if (outer_empty) {
                    result.outer_unseen.emplace(cx, cy);
                }
            } else if (some_empty) {
                result.skipped.emplace(cx, cy);
            }
        }
    }
    return result;
}

std::set<std::pair<int, int>> places_of(const DropSuggestion& result) {
    std::set<std::pair<int, int>> places;
    for (const PlaceCheck& p : result.places) {
        places.emplace(p.forward_cells, p.right_cells);
    }
    return places;
}

}  // namespace

// 半個像素、t_cam、傾斜算錯，搜尋到的位置集合都會變（M1 spec 的 Testing Decisions）
TEST_CASE("suggest: the searched places are where Z and the ring are fully in view") {
    const Config base = load_config(kConfigPath);
    Config config = base;
    Pose pose = hover(7.4);
    double margin = 0.005;
    SUBCASE("level") { margin = 0.0; }
    SUBCASE("roll 3 degrees") { pose.roll = 3.0 * kDegree; }
    SUBCASE("pitch 3 degrees") { pose.pitch = 3.0 * kDegree; }
    SUBCASE("camera 0.15 m right") {
        config.camera.t_cam = {0.0, 0.15, 0.0};
        margin = 0.0;
    }
    SUBCASE("camera 0.15 m right, roll 3 and pitch 3 degrees") {
        config.camera.t_cam = {0.0, 0.15, 0.0};
        pose.roll = 3.0 * kDegree;
        pose.pitch = 3.0 * kDegree;
    }
    const DropSuggestion result = suggest(config, {}, pose).suggestion;
    const std::set<std::pair<int, int>> found = places_of(result);
    const ExpectedPlaces expected = expected_places(config, pose, margin);
    CHECK(expected.searched.size() > 1000);
    CHECK_FALSE(expected.outer_unseen.empty());
    for (const PlaceCheck& p : result.places) {
        CAPTURE(p.forward_cells);
        CAPTURE(p.right_cells);
        const std::pair<int, int> place{p.forward_cells, p.right_cells};
        if (p.outer_seen) {
            CHECK(expected.outer_unseen.count(place) == 0);
        } else {
            CHECK(expected.outer_seen.count(place) == 0);
        }
    }
    for (const auto& place : expected.searched) {
        CAPTURE(place.first);
        CAPTURE(place.second);
        CHECK(found.count(place) == 1);
    }
    for (const auto& place : expected.skipped) {
        CAPTURE(place.first);
        CAPTURE(place.second);
        CHECK(found.count(place) == 0);
    }
}

// 差半個像素時，7.4 m 高左右會差一排
TEST_CASE("suggest: level with the camera at the centre, the searched places are symmetric") {
    const Config config = load_config(kConfigPath);
    const std::set<std::pair<int, int>> found = places_of(suggest(config, {}, hover(7.4)).suggestion);
    REQUIRE_FALSE(found.empty());
    for (const auto& [f, r] : found) {
        CAPTURE(f);
        CAPTURE(r);
        CHECK(found.count({-f, r}) == 1);
        CHECK(found.count({f, -r}) == 1);
    }
}

namespace {

// 機身在 (north, east) 上空 height_m，正下方有 2 × 2 × 1 m 的坑：推薦點不在正下方
Scene pit_below(double north, double east) {
    Scene scene;
    scene.pits.push_back({{north - 1.0, north + 1.0, east - 1.0, east + 1.0}, 1.0});
    return scene;
}

// 機身在 (north, east) 上空，十字形的坑（寬 2 m、深 1 m，沿南北和東西）：推薦點在斜對角，forward、right 都不是 0
Scene cross_below(double north, double east) {
    Scene scene;
    scene.pits.push_back({{north - 1.0, north + 1.0, east - 30.0, east + 30.0}, 1.0});
    scene.pits.push_back({{north - 30.0, north + 30.0, east - 1.0, east + 1.0}, 1.0});
    return scene;
}

}  // namespace

// north、east = 無人機 NE + Rz(yaw)·(forward, right)；down = 地面的 NED 高度（§8.5）
TEST_CASE("suggest: world coordinates follow the heading") {
    const Config config = load_config(kConfigPath);
    Pose pose = hover(7.5);
    pose.north_m = 30.0;
    pose.east_m = -12.0;
    double north_per_forward = 0, north_per_right = 0, east_per_forward = 0, east_per_right = 0;
    SUBCASE("north") {
        north_per_forward = 1;
        east_per_right = 1;
    }
    SUBCASE("east") {
        pose.yaw = 90.0 * kDegree;
        north_per_right = -1;
        east_per_forward = 1;
    }
    SUBCASE("south") {
        pose.yaw = 180.0 * kDegree;
        north_per_forward = -1;
        east_per_right = -1;
    }
    SUBCASE("west") {
        pose.yaw = -90.0 * kDegree;
        north_per_right = 1;
        east_per_forward = -1;
    }
    const DropSuggestion result = suggest(config, cross_below(pose.north_m, pose.east_m), pose).suggestion;
    REQUIRE(result.ok);
    const DropPoint& p = *result.point;
    CHECK(std::abs(p.forward_m) > 1.0);
    CHECK(std::abs(p.right_m) > 1.0);
    CHECK(p.north_m == doctest::Approx(30.0 + north_per_forward * p.forward_m + north_per_right * p.right_m));
    CHECK(p.east_m == doctest::Approx(-12.0 + east_per_forward * p.forward_m + east_per_right * p.right_m));
    CHECK(std::abs(p.down_m) < 0.01);
}

// down_m = 無人機 down + o.z + depth_m：相機低於機身中心、傾斜時 o.z 也算進去，結果仍是地面高度
TEST_CASE("suggest: down is the ground's NED height with the camera offset and tilt") {
    Config config = load_config(kConfigPath);
    config.camera.t_cam = {0.2, 0.1, 0.15};
    Pose pose = hover(7.5);
    pose.roll = 3.0 * kDegree;
    pose.pitch = -2.0 * kDegree;
    SUBCASE("ground") {
        const DropSuggestion result = suggest(config, {}, pose).suggestion;
        REQUIRE(result.ok);
        CHECK(std::abs(result.point->down_m) < 0.01);
    }
    SUBCASE("a 10 m roof") {
        Scene roof;
        roof.blocks.push_back({{-20.0, 20.0, -20.0, 20.0}, 10.0});
        pose.down_m = -17.5;
        const DropSuggestion result = suggest(config, roof, pose).suggestion;
        REQUIRE(result.ok);
        CHECK(std::abs(result.point->down_m + 10.0) < 0.01);
    }
}

// yaw 走最短角度（§5 第 2 步）。直接內插會算成朝北（0°）或朝東（85°）
TEST_CASE("suggest: yaw is interpolated the short way round") {
    const Config config = load_config(kConfigPath);
    double yaw_before = 0, yaw_after = 0, expected_yaw = 0;
    std::uint32_t frame_time = 0;
    SUBCASE("179 to -179 degrees, half way is 180") {
        yaw_before = 179.0;
        yaw_after = -179.0;
        expected_yaw = 180.0;
        frame_time = 500;
    }
    SUBCASE("170 to -170 degrees, a quarter of the way is 175") {
        yaw_before = 170.0;
        yaw_after = -170.0;
        expected_yaw = 175.0;
        frame_time = 250;
    }
    Pose pose = hover(7.5);
    pose.yaw = expected_yaw * kDegree;
    DecisionCore core(config);
    core.on_attitude({0, 0.0, 0.0, yaw_before * kDegree}, at(0));
    core.on_attitude({1000, 0.0, 0.0, yaw_after * kDegree}, at(0));
    core.on_position({0, 0.0, 0.0, pose.down_m, 0.0, 0.0}, at(0));
    core.on_position({1000, 0.0, 0.0, pose.down_m, 0.0, 0.0}, at(0));
    core.on_depth({1, frame_time, config.camera.depth.width, config.camera.depth.height,
                   synthetic::synthesize_depth(cross_below(0.0, 0.0), config.camera, pose)},
                  at(0));
    const Results results = core.on_suggest_request({1}, at(0));
    REQUIRE(results.drop_suggestion.has_value());
    REQUIRE(results.drop_suggestion->ok);
    const DropPoint& p = *results.drop_suggestion->point;
    CHECK(std::abs(p.forward_m) > 1.0);
    CHECK(std::abs(p.right_m) > 1.0);
    const double yaw = expected_yaw * kDegree;
    CHECK(p.north_m == doctest::Approx(std::cos(yaw) * p.forward_m - std::sin(yaw) * p.right_m));
    CHECK(p.east_m == doctest::Approx(std::sin(yaw) * p.forward_m + std::cos(yaw) * p.right_m));
}

// north、east、down 也內插到幀時間
TEST_CASE("suggest: the drone's position is interpolated to the frame time") {
    const Config config = load_config(kConfigPath);
    const Pose pose = hover(7.5);
    DecisionCore core(config);
    core.on_attitude({0, 0.0, 0.0, 0.0}, at(0));
    core.on_attitude({1000, 0.0, 0.0, 0.0}, at(0));
    core.on_position({0, 10.0, -4.0, -7.0, 0.0, 0.0}, at(0));
    core.on_position({1000, 14.0, 0.0, -9.0, 0.0, 0.0}, at(0));
    // 幀時間 250 ms：(11, −3, −7.5)
    Pose at_frame = pose;
    at_frame.north_m = 11.0;
    at_frame.east_m = -3.0;
    core.on_depth({1, 250, config.camera.depth.width, config.camera.depth.height,
                   synthetic::synthesize_depth({}, config.camera, at_frame)},
                  at(0));
    const Results results = core.on_suggest_request({1}, at(0));
    REQUIRE(results.drop_suggestion.has_value());
    REQUIRE(results.drop_suggestion->ok);
    const DropPoint& p = *results.drop_suggestion->point;
    CHECK(p.north_m == doctest::Approx(11.0 + p.forward_m));
    CHECK(p.east_m == doctest::Approx(-3.0 + p.right_m));
    CHECK(std::abs(p.down_m) < 0.01);
}

// RGB 像素 (pixel_u, pixel_v) 中心的射線打到地面的位置，跟 Z 中心差不到一個像素的寬度（7.5 m 高約 2.2 cm）；
// u、v 無條件捨去：Z 中心投影回去的連續座標落在那個像素裡
TEST_CASE("suggest: the ray through the suggested pixel hits the ground at the centre of Z") {
    Config config = load_config(kConfigPath);
    Pose pose = hover(7.5);
    SUBCASE("level") {}
    SUBCASE("roll 3, pitch 3 degrees, camera 0.15 m right and 0.1 m forward") {
        config.camera.t_cam = {0.1, 0.15, 0.0};
        pose.roll = 3.0 * kDegree;
        pose.pitch = 3.0 * kDegree;
    }
    const DropSuggestion result = suggest(config, pit_below(0.0, 0.0), pose).suggestion;
    REQUIRE(result.ok);
    const DropPoint& p = *result.point;
    const Intrinsics& rgb = config.camera.rgb;
    const auto [x, y] = ground_hit(config, pose, rgb, p.pixel_u, p.pixel_v);
    CHECK(std::hypot(x - p.forward_m, y - p.right_m) < 7.5 / rgb.fx);

    const Rotation r(pose);
    const Vec3 o = r * config.camera.t_cam;
    const Vec3 b = r.transposed_times({p.forward_m - o[0], p.right_m - o[1], -pose.down_m - o[2]});
    const double u = rgb.fx * b[1] / b[2] + rgb.cx;
    const double v = rgb.fy * -b[0] / b[2] + rgb.cy;
    CHECK(p.pixel_u <= u);
    CHECK(u < p.pixel_u + 1);
    CHECK(p.pixel_v <= v);
    CHECK(v < p.pixel_v + 1);
}

namespace {

// 測試自己算的 margin：周圍 k 圈合格的鄰居數，跳過的位置算不合格（§8.4）
int margin_of(const DropSuggestion& result, int forward, int right, int rings) {
    std::set<std::pair<int, int>> passed;
    for (const PlaceCheck& p : result.places) {
        if (!p.reason) {
            passed.emplace(p.forward_cells, p.right_cells);
        }
    }
    int margin = 0;
    for (int df = -rings; df <= rings; ++df) {
        for (int dr = -rings; dr <= rings; ++dr) {
            margin += (df != 0 || dr != 0) && passed.count({forward + df, right + dr}) ? 1 : 0;
        }
    }
    return margin;
}

// 推薦點的格子座標
std::pair<int, int> cells_of(const Config& config, const DropPoint& point) {
    const double s = config.grid.cell_size_m;
    return {static_cast<int>(std::lround(point.forward_m / s)), static_cast<int>(std::lround(point.right_m / s))};
}

// 合格位置中 margin 最大的，再取離正下方最近的：回傳 (margin, 格數平方, 這些位置)
struct Best {
    int margin = -1;
    long distance = 0;
    std::vector<std::pair<int, int>> places;
};

Best best_of(const DropSuggestion& result, int rings) {
    Best best;
    for (const PlaceCheck& p : result.places) {
        if (p.reason) {
            continue;
        }
        const int margin = margin_of(result, p.forward_cells, p.right_cells, rings);
        const long distance = static_cast<long>(p.forward_cells) * p.forward_cells +
                              static_cast<long>(p.right_cells) * p.right_cells;
        if (margin > best.margin || (margin == best.margin && distance < best.distance)) {
            best = {margin, distance, {}};
        }
        if (margin == best.margin && distance == best.distance) {
            best.places.emplace_back(p.forward_cells, p.right_cells);
        }
    }
    return best;
}

}  // namespace

TEST_CASE("suggest: a 2 x 2 x 1 m pit right below picks the nearest place with a full margin") {
    const Config config = load_config(kConfigPath);
    const int rings = config.suggest.neighbor_rings;
    const DropSuggestion result = suggest(config, pit_below(0.0, 0.0), hover(7.5)).suggestion;
    REQUIRE(result.ok);
    const Best best = best_of(result, rings);
    CHECK(best.margin == (2 * rings + 1) * (2 * rings + 1) - 1);
    // 坑邊 1 m＋Zw/2＋r = 2.25 m 以內都不合格
    CHECK(best.distance >= 81);
    const auto chosen = cells_of(config, *result.point);
    CHECK(margin_of(result, chosen.first, chosen.second, rings) == best.margin);
    CHECK(static_cast<long>(chosen.first) * chosen.first + static_cast<long>(chosen.second) * chosen.second ==
          best.distance);
    // 平手時取 forward、right 最小的
    REQUIRE(best.places.size() > 1);
    CHECK(chosen == best.places.front());
}

// 寬 2.75 m 放不下 Zw + 2r + 2k·s = 3 m：有合格的位置，但沒有 margin 滿分的
TEST_CASE("suggest: a 2.75 m wide roof picks the largest margin, then the nearest") {
    const Config config = load_config(kConfigPath);
    const int rings = config.suggest.neighbor_rings;
    Scene roof;
    roof.blocks.push_back({{-30.0, 30.0, 0.125, 2.875}, 10.0});
    const Suggested suggested = suggest(config, roof, hover(17.5));
    const DropSuggestion& result = suggested.suggestion;
    REQUIRE(result.ok);
    const Best best = best_of(result, rings);
    CHECK(best.margin > 0);
    CHECK(best.margin < (2 * rings + 1) * (2 * rings + 1) - 1);
    const auto chosen = cells_of(config, *result.point);
    CHECK(margin_of(result, chosen.first, chosen.second, rings) == best.margin);
    CHECK(static_cast<long>(chosen.first) * chosen.first + static_cast<long>(chosen.second) * chosen.second ==
          best.distance);
    // 推薦點在屋頂上，正下方是屋頂邊：height_diff = agl − depth_m
    CHECK(std::abs(result.point->depth_m - 7.5) < 0.01);
    REQUIRE(suggested.height->agl.has_value());
    REQUIRE(result.point->height_diff_m.has_value());
    CHECK(*result.point->height_diff_m == doctest::Approx(*suggested.height->agl - result.point->depth_m));
}

// 每 1.5 m 一個 0.5 × 0.5 × 1 m 的坑，任何 Z＋外圈都會碰到
TEST_CASE("suggest: pits everywhere is terrain, with counts matching the diagnostics") {
    const Config config = load_config(kConfigPath);
    Scene scene;
    for (int i = -12; i <= 12; ++i) {
        for (int j = -12; j <= 12; ++j) {
            scene.pits.push_back({{i * 1.5 - 0.25, i * 1.5 + 0.25, j * 1.5 - 0.25, j * 1.5 + 0.25}, 1.0});
        }
    }
    const DropSuggestion result = suggest(config, scene, hover(7.5)).suggestion;
    CHECK(name(result.reason) == "terrain");
    check_not_found(result);
    std::map<SuggestReason, int> counts = kNoCounts;
    for (const PlaceCheck& p : result.places) {
        REQUIRE(p.reason.has_value());
        ++counts[*p.reason];
    }
    CHECK(result.counts == counts);
    CHECK(result.counts.at(SuggestReason::terrain) > 0);
}

// 正下方量不到（水面、深坑）時照常搜尋（§8.2）
TEST_CASE("suggest: pixels set to 0 right below still find a point, without height_diff") {
    const Config config = load_config(kConfigPath);
    const Intrinsics& k = config.camera.depth;
    // 7.5 m 高，降採樣像素約 8.9 cm：中央 24 × 24 像素約 2.1 m 見方，蓋住 Z
    synthetic::Options options;
    options.invalid.push_back({static_cast<int>(k.cx) - 12, static_cast<int>(k.cy) - 12, 24, 24});
    const Suggested result = suggest(config, {}, hover(7.5), options);
    REQUIRE(result.height.has_value());
    REQUIRE_FALSE(result.height->agl.has_value());
    REQUIRE(result.suggestion.ok);
    CHECK_FALSE(result.suggestion.point->height_diff_m.has_value());
    CHECK(std::abs(result.suggestion.point->depth_m - 7.5) < 0.01);
    // 只有無效像素的格子不是 0 個點：Z 在那裡的位置有搜尋，判 invalid_depth
    bool below = false;
    for (const PlaceCheck& p : result.suggestion.places) {
        if (p.forward_cells == 0 && p.right_cells == 0) {
            below = true;
            CHECK(name(p.reason) == "invalid_depth");
        }
    }
    CHECK(below);
}

TEST_CASE("suggest: the same data gives the same result twice") {
    const Config config = load_config(kConfigPath);
    Pose pose = hover(7.5);
    pose.roll = 2.0 * kDegree;
    synthetic::Options options;
    options.noise_stddev_m = 0.02;
    DecisionCore core(config);
    for (const std::uint32_t t : {0u, 1000u}) {
        core.on_attitude({t, pose.roll, pose.pitch, pose.yaw}, at(0));
        core.on_position({t, pose.north_m, pose.east_m, pose.down_m, 0.0, 0.0}, at(0));
    }
    core.on_depth({1, 500, config.camera.depth.width, config.camera.depth.height,
                   synthetic::synthesize_depth(pit_below(0.0, 0.0), config.camera, pose, options)},
                  at(0));
    const DropSuggestion first = *core.on_suggest_request({1}, at(0)).drop_suggestion;
    const DropSuggestion second = *core.on_suggest_request({2}, at(0)).drop_suggestion;
    REQUIRE(first.ok);
    REQUIRE(second.ok);
    CHECK(first.point->forward_m == second.point->forward_m);
    CHECK(first.point->right_m == second.point->right_m);
    CHECK(first.point->depth_m == second.point->depth_m);
    CHECK(first.point->pixel_u == second.point->pixel_u);
    CHECK(first.point->pixel_v == second.point->pixel_v);
    REQUIRE(first.places.size() == second.places.size());
    for (std::size_t i = 0; i < first.places.size(); ++i) {
        CHECK(name(first.places[i].reason) == name(second.places[i].reason));
    }
}

// yaw 超過 ±(π + 1e-6)（含 NaN、inf）的姿態整筆不收，float 的 ±π 要收（03 的 Comments）
TEST_CASE("suggest: an attitude with yaw outside +-pi or not finite is ignored") {
    const Config config = load_config(kConfigPath);
    const Pose pose = hover(7.5);
    const std::vector<std::uint16_t> flat = synthetic::synthesize_depth({}, config.camera, pose);
    DecisionCore core(config);
    core.on_position({0, 0.0, 0.0, -7.5, 0.0, 0.0}, at(0));
    core.on_position({1000, 0.0, 0.0, -7.5, 0.0, 0.0}, at(0));
    core.on_attitude({0, 0.0, 0.0, 0.0}, at(0));
    Attitude bad{1000, 0.0, 0.0, 0.0};
    SUBCASE("NaN") { bad.yaw = std::numeric_limits<double>::quiet_NaN(); }
    SUBCASE("inf") { bad.yaw = std::numeric_limits<double>::infinity(); }
    SUBCASE("-4") { bad.yaw = -4.0; }
    SUBCASE("just past float pi") { bad.yaw = 3.1416; }
    core.on_attitude(bad, at(0));
    // 沒收到 1000 ms 那一筆時，500 ms 的幀內插不到
    core.on_depth({1, 500, config.camera.depth.width, config.camera.depth.height, flat}, at(0));
    CHECK(name(core.on_suggest_request({1}, at(0)).drop_suggestion->reason) == "no_px4");
}

TEST_CASE("suggest: an attitude with yaw at +-pi in float is kept") {
    const Config config = load_config(kConfigPath);
    const auto float_pi = static_cast<double>(static_cast<float>(3.14159265358979323846));
    const double yaw = GENERATE(float_pi, -float_pi);
    Pose pose = hover(7.5);
    pose.yaw = yaw;
    const std::vector<std::uint16_t> flat = synthetic::synthesize_depth({}, config.camera, pose);
    CHECK(suggest(config, pose, flat).suggestion.ok);
}

// north、east、down 不是有限值的位置整筆不收（05 已經檢查 vx、vy）
TEST_CASE("suggest: a position whose north, east or down is not finite is ignored") {
    const Config config = load_config(kConfigPath);
    const std::vector<std::uint16_t> flat = synthetic::synthesize_depth({}, config.camera, hover(7.5));
    DecisionCore core(config);
    core.on_attitude({0, 0.0, 0.0, 0.0}, at(0));
    core.on_attitude({1000, 0.0, 0.0, 0.0}, at(0));
    core.on_position({0, 0.0, 0.0, -7.5, 0.0, 0.0}, at(0));
    Position bad{1000, 0.0, 0.0, -7.5, 0.0, 0.0};
    SUBCASE("north NaN") { bad.north_m = std::numeric_limits<double>::quiet_NaN(); }
    SUBCASE("east inf") { bad.east_m = std::numeric_limits<double>::infinity(); }
    SUBCASE("down -inf") { bad.down_m = -std::numeric_limits<double>::infinity(); }
    core.on_position(bad, at(0));
    core.on_depth({1, 500, config.camera.depth.width, config.camera.depth.height, flat}, at(0));
    CHECK(name(core.on_suggest_request({1}, at(0)).drop_suggestion->reason) == "no_px4");
}

// 斜面上基準面是斜的，每個位置的 LOW、HIGH 要用那個位置的細格中心算。
// 離地 6.5 m：再高的話斜面低的那一邊超過 8 m，會是 too_high
TEST_CASE("suggest: sloped ground 9 degrees blocks 5% or fewer of the fully seen places") {
    const Config config = load_config(kConfigPath);
    Scene slope;
    SUBCASE("rising to the north") { slope.rise_per_north = std::tan(9.0 * kDegree); }
    SUBCASE("rising to the east") { slope.rise_per_east = std::tan(9.0 * kDegree); }
    const DropSuggestion result = suggest(config, slope, hover(6.5)).suggestion;
    CHECK(result.ok);
    int seen = 0;
    int blocked = 0;
    for (const PlaceCheck& place : result.places) {
        if (place.outer_seen) {
            ++seen;
            blocked += place.reason ? 1 : 0;
        }
    }
    MESSAGE("blocked " << blocked << " of " << seen);
    CHECK(seen > 1000);
    CHECK(blocked * 20 <= seen);
}

// 設定檔允許很大的傾角時，無效像素的射線幾乎水平、落點非常遠：細格只涵蓋水平 2·far_m 以內
TEST_CASE("suggest: a steep tilt allowed by the config still answers") {
    Config config = load_config(kConfigPath);
    config.limits.max_tilt_deg = 60.0;
    Pose pose = hover(3.0);
    pose.roll = 50.0 * kDegree;
    const DropSuggestion result = suggest(config, {}, pose).suggestion;
    CHECK(result.ok);
    const double s = config.grid.cell_size_m;
    for (const PlaceCheck& p : result.places) {
        CHECK(std::abs(p.right_cells * s) <= 2.0 * config.camera.far_m);
    }
}
