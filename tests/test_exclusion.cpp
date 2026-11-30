#include <doctest/doctest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "core/config.h"
#include "core/decision_core.h"
#include "synthetic/synthetic_depth.h"

// 排除清單和「換一個」（dev_board_spec.md §8.8）
using namespace dev_board;
using synthetic::Pose;
using synthetic::Scene;

namespace {

constexpr const char* kConfigPath = "config/dev_board.json";
constexpr double kDegree = 3.14159265358979323846 / 180.0;
constexpr std::uint32_t kFiveMinutesMs = 5 * 60 * 1000;

Pose hover(double height_m) {
    Pose pose;
    pose.down_m = -height_m;
    return pose;
}

// 一架飛機和它的判斷核心。sim time 和本機時鐘一起走：sim time t ms 的事件帶 now = t ms
class Flight {
public:
    explicit Flight(const Config& config) : config_(config), core_(config) {}

    // PX4 在 sim time t − 100、t、t + 100 ms 停在 pose（速度 vx、vy），送一幀 sim time t 的深度。
    // 換姿態的兩幀要隔 200 ms 以上，內插才不會用到上一個姿態
    Results look(const Scene& scene, const Pose& pose, std::uint32_t t, double vx = 0.0, double vy = 0.0,
                 const synthetic::Options& options = {}) {
        for (const std::uint32_t px4 : {t - 100, t, t + 100}) {
            core_.on_attitude({px4, pose.roll, pose.pitch, pose.yaw}, at(t));
            core_.on_position({px4, pose.north_m, pose.east_m, pose.down_m, vx, vy}, at(t));
        }
        now_ = t;
        return core_.on_depth({++frame_id_, t, config_.camera.depth.width, config_.camera.depth.height,
                               synthetic::synthesize_depth(scene, config_.camera, pose, options)},
                              at(t));
    }

    // 只送一筆姿態、位置或深度幀，sim time t
    void attitude_only(const Pose& pose, std::uint32_t t) {
        core_.on_attitude({t, pose.roll, pose.pitch, pose.yaw}, at(now_));
    }
    void position_only(const Pose& pose, std::uint32_t t) {
        core_.on_position({t, pose.north_m, pose.east_m, pose.down_m, 0.0, 0.0}, at(now_));
    }
    void frame_only(const Pose& pose, std::uint32_t t) {
        core_.on_depth({++frame_id_, t, config_.camera.depth.width, config_.camera.depth.height,
                        synthetic::synthesize_depth({}, config_.camera, pose)},
                       at(now_));
    }

    // 按「推薦」；exclude_last 是「換一個」
    DropSuggestion suggest(bool exclude_last = false) {
        const Results results = core_.on_suggest_request({++request_id_, exclude_last}, at(now_));
        REQUIRE(results.drop_suggestion.has_value());
        return *results.drop_suggestion;
    }

    // 按「推薦」，最新一幀還不能用，結果要等
    void suggest_later(bool exclude_last = false) {
        REQUIRE_FALSE(core_.on_suggest_request({++request_id_, exclude_last}, at(now_)).drop_suggestion.has_value());
    }

    // 本機時鐘往前 ms，回傳這時出來的推薦結果
    DropSuggestion wait(std::uint32_t ms) {
        now_ += ms;
        const Results results = core_.on_tick(at(now_));
        REQUIRE(results.drop_suggestion.has_value());
        return *results.drop_suggestion;
    }

    // sim time t − 100 送一幀，t 時按「確認」，從 t 起每 100 ms 送一幀，收滿 drop_check.frames 幀
    DropCheck check(const Scene& scene, const Pose& pose, std::uint32_t t, double vx = 0.0, double vy = 0.0,
                    const synthetic::Options& options = {}) {
        look(scene, pose, t - 100, vx, vy, options);
        core_.on_check_request({++request_id_}, at(t));
        for (int i = 0; i < config_.drop_check.frames; ++i) {
            const Results results = look(scene, pose, t + 100u * static_cast<std::uint32_t>(i), vx, vy, options);
            if (results.drop_check) {
                return *results.drop_check;
            }
        }
        FAIL("the check has no result");
        return {};
    }

private:
    static Now at(std::uint32_t ms) { return Now{} + std::chrono::milliseconds(ms); }

    Config config_;
    DecisionCore core_;
    std::uint32_t frame_id_ = 0;
    std::uint32_t request_id_ = 0;
    std::uint32_t now_ = 0;
};

// 兩個推薦點的水平距離（世界座標）
double apart(const DropPoint& a, const DropPoint& b) { return std::hypot(a.north_m - b.north_m, a.east_m - b.east_m); }

}  // namespace

TEST_CASE("exclusion: another one on flat ground 7.5 m below is at least 2 m from the first") {
    const Config config = load_config(kConfigPath);
    Flight flight(config);
    flight.look({}, hover(7.5), 1000);
    const DropSuggestion first = flight.suggest();
    flight.look({}, hover(7.5), 2000);
    const DropSuggestion second = flight.suggest(true);
    REQUIRE(first.ok);
    REQUIRE(second.ok);
    CHECK(apart(*first.point, *second.point) >= 2.0);
    // 不到 2 m 才跳過：剛好 2 m 的位置照常判斷
    bool two_m_ahead = false;
    for (const PlaceCheck& p : second.places) {
        if (p.forward_cells == 8 && p.right_cells == 0) {
            two_m_ahead = true;
            CHECK(p.reason != SuggestReason::excluded);
        }
    }
    CHECK(two_m_ahead);
}

// 「換一個」加入的時間是最後已知的 sim time（這裡是 PX4 的 2100 ms），5 分鐘後移除
TEST_CASE("exclusion: the first point can be suggested again 5 minutes later") {
    const Config config = load_config(kConfigPath);
    Flight flight(config);
    flight.look({}, hover(7.5), 1000);
    const DropSuggestion first = flight.suggest();
    flight.look({}, hover(7.5), 2000);
    REQUIRE(flight.suggest(true).ok);
    SUBCASE("1 ms short of 5 minutes it is still avoided") {
        flight.look({}, hover(7.5), 2000 + kFiveMinutesMs - 1);
        const DropSuggestion later = flight.suggest();
        REQUIRE(later.ok);
        CHECK(apart(*first.point, *later.point) >= 2.0);
    }
    SUBCASE("5 minutes later it is suggested again") {
        flight.look({}, hover(7.5), 2000 + kFiveMinutesMs);
        const DropSuggestion later = flight.suggest();
        REQUIRE(later.ok);
        CHECK(apart(*first.point, *later.point) == 0.0);
    }
}

namespace {

Pose tilted(double height_m) {
    Pose pose = hover(height_m);
    pose.roll = 6.0 * kDegree;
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

}  // namespace

// Q8：「換一個」被拒絕也算排除，操作員已經說不要那一點
TEST_CASE("exclusion: another one refused while tilted still excludes the point") {
    const Config config = load_config(kConfigPath);
    Flight flight(config);
    flight.look({}, hover(7.5), 1000);
    const DropSuggestion first = flight.suggest();
    REQUIRE(first.ok);
    flight.look({}, tilted(7.5), 2000);
    CHECK(name(flight.suggest(true).reason) == "tilted");
    flight.look({}, hover(7.5), 3000);
    const DropSuggestion steady = flight.suggest();
    REQUIRE(steady.ok);
    CHECK(apart(*first.point, *steady.point) >= 2.0);
}

TEST_CASE("exclusion: a failed suggestion in between keeps the last suggested point") {
    const Config config = load_config(kConfigPath);
    Flight flight(config);
    flight.look({}, hover(7.5), 1000);
    const DropSuggestion first = flight.suggest();
    REQUIRE(first.ok);
    flight.look({}, tilted(7.5), 2000);
    CHECK(name(flight.suggest().reason) == "tilted");
    flight.look({}, hover(7.5), 3000);
    const DropSuggestion another = flight.suggest(true);
    REQUIRE(another.ok);
    CHECK(apart(*first.point, *another.point) >= 2.0);
}

TEST_CASE("exclusion: another one before any point was suggested searches as usual") {
    const Config config = load_config(kConfigPath);
    Flight flight(config);
    SUBCASE("nothing suggested yet") {}
    SUBCASE("only a failed suggestion") {
        flight.look({}, tilted(7.5), 500);
        CHECK(name(flight.suggest().reason) == "tilted");
    }
    flight.look({}, hover(7.5), 1000);
    const DropSuggestion result = flight.suggest(true);
    REQUIRE(result.ok);
    CHECK(result.point->forward_m == 0.0);
    CHECK(result.point->right_m == 0.0);
    CHECK(name(result.reason) == "ok");
}

// 排除後清掉上一次推薦的點：再按「換一個」不會重新加入它、延長它的期限
TEST_CASE("exclusion: the last suggested point is forgotten once it is excluded") {
    const Config config = load_config(kConfigPath);
    Flight flight(config);
    flight.look({}, hover(7.5), 1000);
    const DropSuggestion first = flight.suggest();
    REQUIRE(first.ok);
    flight.look({}, tilted(7.5), 2000);
    CHECK(name(flight.suggest(true).reason) == "tilted");
    flight.look({}, hover(7.5), 100000);
    const DropSuggestion another = flight.suggest(true);
    REQUIRE(another.ok);
    CHECK(apart(*first.point, *another.point) >= 2.0);
    // 第一點在 2100 ms 加入，到期時再按「推薦」又是它
    flight.look({}, hover(7.5), 2000 + kFiveMinutesMs);
    const DropSuggestion later = flight.suggest();
    REQUIRE(later.ok);
    CHECK(apart(*first.point, *later.point) == 0.0);
}

namespace {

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

// 推薦用的那一幀機身在 frame（north、east、yaw）時，Z 中心離 (north, east) 不到 2 m 的位置都是 excluded，
// 其他都不是。離 2 m 不到 1 mm 的位置不看：浮點數可能落在任一邊
void check_excluded_within_2m(const Config& config, const DropSuggestion& result, const Pose& frame, double north,
                              double east) {
    const double s = config.grid.cell_size_m;
    int excluded = 0;
    for (const PlaceCheck& p : result.places) {
        const double forward = p.forward_cells * s;
        const double right = p.right_cells * s;
        const double n = frame.north_m + std::cos(frame.yaw) * forward - std::sin(frame.yaw) * right;
        const double e = frame.east_m + std::sin(frame.yaw) * forward + std::cos(frame.yaw) * right;
        const double distance = std::hypot(n - north, e - east);
        CAPTURE(p.forward_cells);
        CAPTURE(p.right_cells);
        CAPTURE(distance);
        if (distance < 2.0 - 0.001) {
            CHECK(name(p.reason) == "excluded");
            ++excluded;
        } else if (distance > 2.0 + 0.001) {
            CHECK(name(p.reason) != "excluded");
        }
    }
    CHECK(excluded > 0);
}

}  // namespace

// §7：drop_check 判 slope、hole、rough 時把 Z 中心（機身正下方）加入排除清單
TEST_CASE("exclusion: a check that finds a hole, slope or rough avoids 2 m around it") {
    const Config config = load_config(kConfigPath);
    Scene scene;
    std::string reason;
    SUBCASE("hole") {
        scene.pits.push_back({{0.5, 1.0, 0.0, 0.5}, 0.5});
        reason = "hole";
    }
    SUBCASE("slope") {
        scene.rise_per_east = std::tan(11.0 * kDegree);
        reason = "slope";
    }
    SUBCASE("rough") {
        scene.blocks.push_back({{0.0, 0.5, 0.0, 0.5}, 0.6});
        reason = "rough";
    }
    Flight flight(config);
    const DropCheck check = flight.check(scene, hover(3.0), 1000);
    REQUIRE(name(check.reason) == reason);
    // 升到 7.5 m（地面換成平地，只看排除清單）
    flight.look({}, hover(7.5), 3000);
    const DropSuggestion result = flight.suggest();
    REQUIRE(result.ok);
    CHECK(std::hypot(result.point->north_m, result.point->east_m) >= 2.0);
    check_excluded_within_2m(config, result, hover(7.5), 0.0, 0.0);
}

// 跟飛行狀態有關的原因不排除：換高度或穩住後可能就合格
TEST_CASE("exclusion: a check that fails for other reasons does not avoid the place") {
    const Config config = load_config(kConfigPath);
    Pose pose = hover(3.0);
    double vx = 0.0;
    std::string reason;
    SUBCASE("invalid_depth") {
        pose = hover(25.0);
        reason = "invalid_depth";
    }
    SUBCASE("moving") {
        vx = 1.0;
        reason = "moving";
    }
    SUBCASE("tilted") {
        pose = tilted(3.0);
        reason = "tilted";
    }
    SUBCASE("too_high") {
        pose = hover(7.5);
        reason = "too_high";
    }
    Flight flight(config);
    const DropCheck check = flight.check({}, pose, 1000, vx);
    REQUIRE(name(check.reason) == reason);
    flight.look({}, hover(7.5), 3000);
    const DropSuggestion result = flight.suggest();
    REQUIRE(result.ok);
    CHECK(result.point->forward_m == 0.0);
    CHECK(result.point->right_m == 0.0);
    for (const PlaceCheck& p : result.places) {
        CHECK(name(p.reason) != "excluded");
    }
}

// 確認加入的時間是最後一幀的 sim time（1900 ms），不是之後才到的 PX4（2000 ms）
TEST_CASE("exclusion: a place found to be a hole can be suggested again 5 minutes after the last frame") {
    const Config config = load_config(kConfigPath);
    Scene scene;
    scene.pits.push_back({{0.5, 1.0, 0.0, 0.5}, 0.5});
    Flight flight(config);
    REQUIRE(name(flight.check(scene, hover(3.0), 1000).reason) == "hole");
    std::uint32_t t = 0;
    bool avoided = false;
    SUBCASE("1 ms short of 5 minutes it is still avoided") {
        t = 1900 + kFiveMinutesMs - 100 - 1;
        avoided = true;
    }
    SUBCASE("5 minutes later it is suggested again") { t = 1900 + kFiveMinutesMs - 100; }
    // look 的 PX4 比幀晚 100 ms，最後已知的 sim time 是 t + 100
    flight.look({}, hover(7.5), t);
    const DropSuggestion result = flight.suggest();
    REQUIRE(result.ok);
    CHECK((std::hypot(result.point->north_m, result.point->east_m) >= 2.0) == avoided);
}

// 清單存世界座標：機身移動、轉向後，排除的仍是同一個地方
TEST_CASE("exclusion: after moving and turning 90 degrees the same place in the world is excluded") {
    const Config config = load_config(kConfigPath);
    Pose before = hover(7.5);
    before.north_m = 3.0;
    before.east_m = -2.0;
    before.yaw = 20.0 * kDegree;
    Pose after = before;
    after.north_m += 1.1;
    after.east_m += 0.3;
    after.yaw += 90.0 * kDegree;
    Flight flight(config);
    double north = 0.0;
    double east = 0.0;
    DropSuggestion result;
    SUBCASE("another one") {
        flight.look({}, before, 1000);
        const DropSuggestion first = flight.suggest();
        REQUIRE(first.ok);
        north = first.point->north_m;
        east = first.point->east_m;
        flight.look({}, after, 2000);
        result = flight.suggest(true);
    }
    SUBCASE("a check that finds a hole") {
        Pose low = before;
        low.down_m = -3.0;
        Scene scene;
        // 外圈裡的坑，跟著機身的位置和機頭
        const double c = std::cos(low.yaw);
        const double s = std::sin(low.yaw);
        const double n = low.north_m + c * 0.9;
        const double e = low.east_m + s * 0.9;
        scene.pits.push_back({{n - 0.3, n + 0.3, e - 0.3, e + 0.3}, 1.0});
        REQUIRE(name(flight.check(scene, low, 1000).reason) == "hole");
        north = low.north_m;
        east = low.east_m;
        flight.look({}, after, 3000);
        result = flight.suggest();
    }
    REQUIRE(result.ok);
    CHECK(std::hypot(result.point->north_m - north, result.point->east_m - east) >= 2.0);
    check_excluded_within_2m(config, result, after, north, east);
}

// 2.5 m 高時，所有搜尋位置都在正下方 2 m 內
TEST_CASE("exclusion: when every place is excluded the reason is excluded, counted in counts") {
    const Config config = load_config(kConfigPath);
    Flight flight(config);
    flight.look({}, hover(2.5), 1000);
    REQUIRE(flight.suggest().ok);
    flight.look({}, hover(2.5), 2000);
    const DropSuggestion result = flight.suggest(true);
    CHECK_FALSE(result.ok);
    CHECK_FALSE(result.point.has_value());
    CHECK(name(result.reason) == "excluded");
    REQUIRE_FALSE(result.places.empty());
    const std::map<SuggestReason, int> expected{{SuggestReason::too_high, 0},
                                                {SuggestReason::invalid_depth, 0},
                                                {SuggestReason::terrain, 0},
                                                {SuggestReason::excluded, static_cast<int>(result.places.size())}};
    CHECK(result.counts == expected);
}

// 最後已知的 sim time 是姿態、位置、深度幀裡最新的：哪一個跑在前面都算
TEST_CASE("exclusion: the last known sim time comes from whichever source is ahead") {
    const Config config = load_config(kConfigPath);
    Flight flight(config);
    flight.look({}, hover(7.5), 1000);
    const DropSuggestion first = flight.suggest();
    REQUIRE(first.ok);
    SUBCASE("PX4 runs ahead of depth: the exclusion expires by the attitude or position time") {
        flight.look({}, hover(7.5), 2000);
        REQUIRE(flight.suggest(true).ok);  // 2100 ms 加入
        flight.look({}, hover(7.5), 200000);
        bool attitude = false;
        SUBCASE("attitude") { attitude = true; }
        SUBCASE("position") {}
        // 推薦仍用 200000 ms 那一幀，只有 sim time 往前走
        if (attitude) {
            flight.attitude_only(hover(7.5), 2100 + kFiveMinutesMs);
        } else {
            flight.position_only(hover(7.5), 2100 + kFiveMinutesMs);
        }
        const DropSuggestion later = flight.suggest();
        REQUIRE(later.ok);
        CHECK(apart(*first.point, *later.point) == 0.0);
    }
    SUBCASE("a frame runs ahead of PX4: another one is added at the frame time") {
        flight.frame_only(hover(7.5), 5000);  // 內插不到，推薦等到資料過期才回（失敗），但仍先排除
        flight.suggest_later(true);
        CHECK_FALSE(flight.wait(501).ok);
        flight.look({}, hover(7.5), 5000 + kFiveMinutesMs - 100 - 1);
        const DropSuggestion later = flight.suggest();
        REQUIRE(later.ok);
        CHECK(apart(*first.point, *later.point) >= 2.0);
    }
}

// §8.3 的順序：太遠先判 too_high，才看排除清單
TEST_CASE("exclusion: an excluded place that is too far is too_high") {
    const Config config = load_config(kConfigPath);
    Scene scene;
    scene.pits.push_back({{0.5, 1.0, 0.0, 0.5}, 0.5});
    Flight flight(config);
    REQUIRE(name(flight.check(scene, hover(3.0), 1000).reason) == "hole");
    flight.look({}, hover(12.0), 3000);
    const DropSuggestion result = flight.suggest();
    CHECK(name(result.reason) == "too_high");
    REQUIRE_FALSE(result.places.empty());
    CHECK(result.counts.at(SuggestReason::too_high) == static_cast<int>(result.places.size()));
    CHECK(result.counts.at(SuggestReason::excluded) == 0);
}

// §8.3 的順序：被排除的位置不再跑 evaluate，坑旁邊的位置也算 excluded
TEST_CASE("exclusion: excluded places near the hole are excluded, not terrain") {
    const Config config = load_config(kConfigPath);
    Scene scene;
    scene.pits.push_back({{0.5, 1.0, 0.0, 0.5}, 0.5});
    Flight flight(config);
    REQUIRE(name(flight.check(scene, hover(3.0), 1000).reason) == "hole");
    flight.look(scene, hover(7.5), 3000);
    const DropSuggestion result = flight.suggest();
    REQUIRE(result.ok);
    check_excluded_within_2m(config, result, hover(7.5), 0.0, 0.0);
    // 2 m 外碰到坑的位置照常判 terrain
    CHECK(result.counts.empty());
    bool terrain = false;
    for (const PlaceCheck& p : result.places) {
        terrain = terrain || p.reason == SuggestReason::terrain;
    }
    CHECK(terrain);
}
