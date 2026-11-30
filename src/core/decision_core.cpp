#include "core/decision_core.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <utility>

#include "core/angle.h"
#include "core/search.h"
#include "core/terrain.h"

namespace dev_board {
namespace {

using Vec3 = std::array<double, 3>;

// 角度的上限多留一點：MAVLink 是 float，最接近 π 的 float 比 double 的 π 大約 9e-8
constexpr double kMaxAngle = kPi + 1e-6;

// 依 sim time 排好的 PX4 緩衝，加入時丟掉比最新一筆早超過 keep_ms 的
template <class Sample>
void remember(std::vector<Sample>& buffer, const Sample& sample, int keep_ms) {
    const auto later = [](const Sample& a, const Sample& b) { return a.time_boot_ms < b.time_boot_ms; };
    buffer.insert(std::upper_bound(buffer.begin(), buffer.end(), sample, later), sample);
    const std::int64_t oldest = static_cast<std::int64_t>(buffer.back().time_boot_ms) - keep_ms;
    buffer.erase(buffer.begin(),
                 std::find_if(buffer.begin(), buffer.end(), [oldest](const Sample& s) {
                     return static_cast<std::int64_t>(s.time_boot_ms) >= oldest;
                 }));
}

// 夾住時間 t 的前後兩筆，t = before + a·(after − before)。剛好相等時 before、after 是同一筆
template <class Sample>
struct Bracket {
    const Sample* before;
    const Sample* after;
    double a;
};

template <class Sample>
std::optional<Bracket<Sample>> bracket(const std::vector<Sample>& buffer, std::int64_t t) {
    const auto after = std::find_if(buffer.begin(), buffer.end(), [t](const Sample& s) {
        return static_cast<std::int64_t>(s.time_boot_ms) >= t;
    });
    if (after == buffer.end()) {
        return std::nullopt;  // 後一筆還沒到
    }
    if (static_cast<std::int64_t>(after->time_boot_ms) == t) {
        return Bracket<Sample>{&*after, &*after, 0.0};
    }
    if (after == buffer.begin()) {
        return std::nullopt;  // 比緩衝區最舊的還早
    }
    const Sample& before = *(after - 1);
    const double a = static_cast<double>(t - static_cast<std::int64_t>(before.time_boot_ms)) /
                     static_cast<double>(after->time_boot_ms - before.time_boot_ms);
    return Bracket<Sample>{&before, &*after, a};
}

double lerp(double from, double to, double a) { return from + a * (to - from); }

// 只有確認結果（可能是空的）的事件結果
Results with_check(std::optional<DropCheck> check) {
    Results results;
    results.drop_check = std::move(check);
    return results;
}

// 高度和確認結果
Results with_height(const Height& height, std::optional<DropCheck> check) {
    Results results = with_check(std::move(check));
    results.height = height;
    return results;
}

// 調整到 −π～π
double wrap_angle(double angle) { return std::remainder(angle, 2.0 * kPi); }

// 每個原因的幀數，只列出現過的
std::map<CheckReason, int> count_frame_reasons(const std::vector<FrameCheck>& frames) {
    std::map<CheckReason, int> counts;
    for (const FrameCheck& f : frames) {
        if (f.reason) {
            ++counts[*f.reason];
        }
    }
    return counts;
}

// 機身 FRD ↔ 水平座標系：R = Ry(pitch)·Rx(roll)，不含 yaw（§5 第 5 步）
class Tilt {
public:
    explicit Tilt(const Attitude& attitude)
        : cr_(std::cos(attitude.roll)),
          sr_(std::sin(attitude.roll)),
          cp_(std::cos(attitude.pitch)),
          sp_(std::sin(attitude.pitch)) {}

    // R·b
    Vec3 to_horizontal(const Vec3& b) const {
        const double y = cr_ * b[1] - sr_ * b[2];
        const double z = sr_ * b[1] + cr_ * b[2];
        return {cp_ * b[0] + sp_ * z, y, cp_ * z - sp_ * b[0]};
    }
    // Rᵀ·h
    Vec3 to_body(const Vec3& h) const {
        const double x = cp_ * h[0] - sp_ * h[2];
        const double z = sp_ * h[0] + cp_ * h[2];
        return {x, cr_ * h[1] + sr_ * z, cr_ * z - sr_ * h[1]};
    }

private:
    double cr_;
    double sr_;
    double cp_;
    double sp_;
};

// 傾角：機身 z 軸跟鉛直的夾角
double tilt_of(const Attitude& attitude) { return std::acos(std::cos(attitude.roll) * std::cos(attitude.pitch)); }

// 水平座標系的點投影到影像的連續座標（§8.5）：先減掉 o.x、o.y 回到相機原點，再轉回相機座標
struct ImagePoint {
    double u;
    double v;
    double z;  // 相機座標的深度，≤ 0 時在相機後面
};

ImagePoint to_image(const Tilt& tilt, const Vec3& o, double x, double y, double depth, const Intrinsics& k) {
    const Vec3 b = tilt.to_body({x - o[0], y - o[1], depth});
    // 機身 FRD → 相機光學座標：(x_c, y_c, z_c) = (y_b, −x_b, z_b)
    return {k.fx * b[1] / b[2] + k.cx, k.fy * -b[0] / b[2] + k.cy, b[2]};
}

}  // namespace

// §5 第 3～7 步：把每個有效點放進細格，無效像素沿射線打到中位數高度的水平面，算進落點那格的無效數。
// half 有值時細格以原點為中心、每邊 2·half 格（drop_check 和 agl 用的 Z、外圈和外圈外面一格）；
// 沒有值時涵蓋所有落點（推薦），但不超過水平 2·far_m：傾斜很大時無效像素的射線幾乎水平，落點會非常遠
terrain::Grid DecisionCore::project(const DepthFrame& frame, const Attitude& attitude, std::optional<int> half) const {
    const Tilt tilt(attitude);
    const Vec3 o = tilt.to_horizontal(config_.camera.t_cam);
    const Intrinsics& k = config_.camera.depth;
    const double s = config_.grid.cell_size_m;

    struct Point {
        double x;
        double y;
    };
    std::vector<Point> valid;
    std::vector<double> heights;  // valid 的 h
    for (int v = 0; v < k.height; ++v) {
        for (int u = 0; u < k.width; ++u) {
            const std::uint16_t mm = frame.depth_mm[static_cast<std::size_t>(v) * k.width + u];
            if (mm == 0) {
                continue;
            }
            const double z = mm / 1000.0;
            // 相機光學座標 → 機身 FRD：(x_b, y_b, z_b) = (−y_c, x_c, z_c)
            const Vec3 q = tilt.to_horizontal({-z * ray_y_[v], z * ray_x_[u], z});
            valid.push_back({q[0] + o[0], q[1] + o[1]});
            heights.push_back(-q[2]);  // h 不加 o.z，從相機量起
        }
    }

    // 第 7 步：深度 1 的射線方向打到 h = h_med，要往下（d.z > 0）而且 h_med 在相機下面才打得到。
    // 沒有有效點時沒有中位數：所有細格都是 0 個點，沒有 h20 要算
    std::vector<Point> invalid;
    if (!heights.empty()) {
        const double h_med = terrain::median(heights);
        for (int v = 0; v < k.height; ++v) {
            for (int u = 0; u < k.width; ++u) {
                if (frame.depth_mm[static_cast<std::size_t>(v) * k.width + u] != 0) {
                    continue;
                }
                const Vec3 d = tilt.to_horizontal({-ray_y_[v], ray_x_[u], 1.0});
                const double z = -h_med / d[2];
                if (d[2] > 0.0 && z > 0.0) {
                    invalid.push_back({z * d[0] + o[0], z * d[1] + o[1]});
                }
            }
        }
    }

    int x_begin = 0;
    int x_end = 0;
    int y_begin = 0;
    int y_end = 0;
    if (half) {
        x_begin = y_begin = -*half;
        x_end = y_end = *half;
    } else {
        const double limit = std::ceil(2.0 * config_.camera.far_m / s);
        double x_min = limit, x_max = -limit, y_min = limit, y_max = -limit;
        for (const std::vector<Point>* points : {&valid, &invalid}) {
            for (const Point& p : *points) {
                x_min = std::min(x_min, std::floor(p.x / s));
                x_max = std::max(x_max, std::floor(p.x / s));
                y_min = std::min(y_min, std::floor(p.y / s));
                y_max = std::max(y_max, std::floor(p.y / s));
            }
        }
        if (x_min <= x_max) {
            x_begin = static_cast<int>(std::max(x_min, -limit));
            x_end = static_cast<int>(std::min(x_max, limit - 1.0)) + 1;
            y_begin = static_cast<int>(std::max(y_min, -limit));
            y_end = static_cast<int>(std::min(y_max, limit - 1.0)) + 1;
        }
    }
    terrain::Grid grid(x_begin, x_end, y_begin, y_end, s);
    for (std::size_t i = 0; i < valid.size(); ++i) {
        grid.add_valid(valid[i].x, valid[i].y, heights[i]);
    }
    for (const Point& p : invalid) {
        grid.add_invalid(p.x, p.y);
    }
    grid.finish(config_.evaluate.low_percentile);
    return grid;
}

DecisionCore::DecisionCore(const Config& config) : config_(config) {
    const Intrinsics& k = config_.camera.depth;
    for (int u = 0; u < k.width; ++u) {
        ray_x_.push_back((u + 0.5 - k.cx) / k.fx);
    }
    for (int v = 0; v < k.height; ++v) {
        ray_y_.push_back((v + 0.5 - k.cy) / k.fy);
    }
}

Results DecisionCore::on_attitude(const Attitude& attitude, Now now) {
    const Results expired = with_check(settle_check(now));
    // 任一個角度超過 ±kMaxAngle（含 NaN、inf）整筆不收：進到後面會變成未定義的浮點數轉整數，
    // 很大的有限值內插時也會溢位
    if (!(std::abs(attitude.roll) <= kMaxAngle) || !(std::abs(attitude.pitch) <= kMaxAngle) ||
        !(std::abs(attitude.yaw) <= kMaxAngle)) {
        return expired;
    }
    remember(attitudes_, attitude, config_.timing.px4_buffer_ms);
    attitude_at_ = now;
    see_sim_time(attitude.time_boot_ms);
    return expired;
}

Results DecisionCore::on_position(const Position& position, Now now) {
    const Results expired = with_check(settle_check(now));
    // 任一個值不是有限值整筆不收：內插出 NaN 時 moving 的比較不成立，在移動也會判合格；
    // 推薦點的世界座標也會是 NaN
    if (!std::isfinite(position.north_m) || !std::isfinite(position.east_m) || !std::isfinite(position.down_m) ||
        !std::isfinite(position.vx_mps) || !std::isfinite(position.vy_mps)) {
        return expired;
    }
    remember(positions_, position, config_.timing.px4_buffer_ms);
    position_at_ = now;
    see_sim_time(position.time_boot_ms);
    return expired;
}

Results DecisionCore::on_depth(const DepthFrame& frame, Now now) {
    const Intrinsics& k = config_.camera.depth;
    if (frame.width != k.width || frame.height != k.height) {
        throw std::invalid_argument("DecisionCore::on_depth: frame size does not match camera.depth");
    }
    if (frame.depth_mm.size() != static_cast<std::size_t>(frame.width) * static_cast<std::size_t>(frame.height)) {
        throw std::invalid_argument("DecisionCore::on_depth: depth_mm is not width x height");
    }
    // 期限到了這一幀就不算進確認：先回 no_depth
    std::optional<DropCheck> check = settle_check(now);
    depth_at_ = now;
    last_frame_timestamp_ = frame.timestamp_ms;
    see_sim_time(frame.timestamp_ms);
    const DataState now_state = state(now);
    latest_.reset();
    if (now_state != DataState::ok) {
        return with_height({std::nullopt, now_state}, check);
    }
    // §5 第 2 步：姿態和位置都要夾得住才算能用
    const std::int64_t t = static_cast<std::int64_t>(frame.timestamp_ms);
    const auto attitude = bracket(attitudes_, t);
    const auto position = bracket(positions_, t);
    if (!attitude || !position) {
        return with_check(check);
    }
    const Attitude& a1 = *attitude->before;
    const Attitude& a2 = *attitude->after;
    const Position& p1 = *position->before;
    const Position& p2 = *position->after;
    const double attitude_a = attitude->a;
    const double position_a = position->a;
    // yaw 走最短角度：機頭朝南時 yaw 在 ±π 跳，直接內插會算成朝北。
    // 結果可能稍微超出 ±π，只拿來算 cos、sin，不用再調整
    const double yaw = a1.yaw + attitude_a * wrap_angle(a2.yaw - a1.yaw);
    const Attitude at_frame{a1.time_boot_ms, lerp(a1.roll, a2.roll, attitude_a), lerp(a1.pitch, a2.pitch, attitude_a),
                            yaw};
    const Position position_at_frame{p1.time_boot_ms,
                                     lerp(p1.north_m, p2.north_m, position_a),
                                     lerp(p1.east_m, p2.east_m, position_a),
                                     lerp(p1.down_m, p2.down_m, position_a),
                                     lerp(p1.vx_mps, p2.vx_mps, position_a),
                                     lerp(p1.vy_mps, p2.vy_mps, position_a)};
    latest_ = UsableFrame{frame, at_frame, position_at_frame};
    const terrain::Grid grid = project(frame, at_frame, terrain::cells_to_ring_edge(config_) + 1);
    const std::optional<double> height = terrain::zone_depth(grid, config_.zone.width_cells);
    if (check_) {
        check = collect(frame, check_frame(grid, height, at_frame, position_at_frame));
        // §7 自動排除：地形的原因才加入，Z 中心就是機身正下方（最後一幀）
        if (check && check->reason && terrain::is_terrain(*check->reason)) {
            excluded_.push_back({{position_at_frame.north_m, position_at_frame.east_m}, frame.timestamp_ms});
        }
    }
    return with_height({height, DataState::ok}, check);
}

Results DecisionCore::on_check_request(const CheckRequest& request, Now now) {
    const Results expired = with_check(settle_check(now));
    // 只跟等待中的確認比：比它小或相同（重送）的不取代它（05 的決定 O1）
    if (check_ && request.request_id <= check_->request_id) {
        return expired;
    }
    check_ = PendingCheck{request.request_id, now + std::chrono::milliseconds(config_.drop_check.max_wait_ms), {}};
    // §5：資料過期時馬上回
    if (std::optional<DropCheck> stale = settle_check(now)) {
        return with_check(stale);
    }
    return expired;
}

Results DecisionCore::on_suggest_request(const SuggestRequest& request, Now now) {
    Results results = with_check(settle_check(now));
    // §8.8：先排除上一次推薦的點，再做前置檢查
    if (request.exclude_last && last_suggested_) {
        excluded_.push_back({*last_suggested_, *sim_time_ms_});
        last_suggested_.reset();
    }
    forget_expired_exclusions();
    results.drop_suggestion = suggest(request, now);
    if (results.drop_suggestion->ok) {
        last_suggested_ = WorldPoint{results.drop_suggestion->point->north_m, results.drop_suggestion->point->east_m};
    }
    return results;
}

void DecisionCore::see_sim_time(std::uint64_t time_ms) {
    if (!sim_time_ms_ || time_ms > *sim_time_ms_) {
        sim_time_ms_ = time_ms;
    }
}

void DecisionCore::forget_expired_exclusions() {
    if (!sim_time_ms_) {
        return;
    }
    const std::uint64_t now = *sim_time_ms_;
    const auto expire_ms = static_cast<std::uint64_t>(config_.suggest.exclude_expire_ms);
    excluded_.erase(std::remove_if(excluded_.begin(), excluded_.end(),
                                   [&](const Exclusion& e) { return now - e.added_ms >= expire_ms; }),
                    excluded_.end());
}

DecisionCore::WorldPoint DecisionCore::to_world(const Position& position, double yaw, double forward_m,
                                                double right_m) {
    const double cos_yaw = std::cos(yaw);
    const double sin_yaw = std::sin(yaw);
    return {position.north_m + cos_yaw * forward_m - sin_yaw * right_m,
            position.east_m + sin_yaw * forward_m + cos_yaw * right_m};
}

// §8.2～8.6
DropSuggestion DecisionCore::suggest(const SuggestRequest& request, Now now) const {
    DropSuggestion result{request.request_id, last_frame_timestamp_, false, std::nullopt, std::nullopt, {}, {}};
    const auto fail = [&](SuggestReason reason) {
        result.reason = reason;
        result.counts = search::count_reasons({});
        return result;
    };
    // §8.2 第 1 步。最新一幀內插不到時 §5 是先等它或下一個能用的幀，最多 500 ms（08），現在直接回 no_px4
    const DataState now_state = state(now);
    if (now_state == DataState::no_depth) {
        return fail(SuggestReason::no_depth);
    }
    if (now_state == DataState::no_px4 || !latest_) {
        return fail(SuggestReason::no_px4);
    }
    const Attitude& attitude = latest_->attitude;
    const Position& position = latest_->position;
    if (tilt_of(attitude) > config_.limits.max_tilt_deg * kDegree) {
        return fail(SuggestReason::tilted);
    }
    const terrain::Grid grid = project(latest_->frame, attitude, std::nullopt);
    const int zone_cells = config_.zone.width_cells;
    const std::optional<double> agl = terrain::zone_depth(grid, zone_cells);
    // §8.2 第 3 步：視野放不下一個 Z＋外圈。agl 量不到時跳過，照常搜尋
    const Intrinsics& k = config_.camera.depth;
    if (agl && 2.0 * *agl * (k.height / 2.0 / k.fy) < config_.zone.width_m + 2.0 * config_.zone.ring_width_m) {
        return fail(SuggestReason::too_low);
    }

    // §8.8：Z 中心離清單中任一點的水平距離 < 排除半徑就跳過
    const double s = config_.grid.cell_size_m;
    const double radius = config_.suggest.exclude_radius_m;
    result.places = search::places(grid, config_, [&](int forward_cells, int right_cells) {
        const WorldPoint centre = to_world(position, attitude.yaw, forward_cells * s, right_cells * s);
        return std::any_of(excluded_.begin(), excluded_.end(), [&](const Exclusion& e) {
            return std::hypot(centre.north_m - e.point.north_m, centre.east_m - e.point.east_m) < radius;
        });
    });
    const std::optional<std::size_t> chosen = search::choose(result.places, config_.suggest.neighbor_rings);
    if (!chosen) {
        result.counts = search::count_reasons(result.places);
        result.reason = search::most_common(result.counts);
        return result;
    }
    // §8.5
    const PlaceCheck& place = result.places[*chosen];
    DropPoint point{};
    point.forward_m = place.forward_cells * s;
    point.right_m = place.right_cells * s;
    point.depth_m = *terrain::zone_depth(grid, zone_cells, {place.forward_cells, place.right_cells});
    const WorldPoint world = to_world(position, attitude.yaw, point.forward_m, point.right_m);
    point.north_m = world.north_m;
    point.east_m = world.east_m;
    const Tilt tilt(attitude);
    const Vec3 o = tilt.to_horizontal(config_.camera.t_cam);
    point.down_m = position.down_m + o[2] + point.depth_m;
    const ImagePoint pixel = to_image(tilt, o, point.forward_m, point.right_m, point.depth_m, config_.camera.rgb);
    point.pixel_u = static_cast<int>(std::floor(pixel.u));
    point.pixel_v = static_cast<int>(std::floor(pixel.v));
    if (agl) {
        point.height_diff_m = *agl - point.depth_m;
    }
    result.ok = true;
    result.reason.reset();
    result.counts.clear();
    result.point = point;
    return result;
}

// §7 每幀一個結果：依序檢查，第一個成立的就是這一幀的原因
std::optional<CheckReason> DecisionCore::check_frame(const terrain::Grid& grid, std::optional<double> agl,
                                                     const Attitude& attitude, const Position& position) const {
    if (tilt_of(attitude) > config_.limits.max_tilt_deg * kDegree) {
        return CheckReason::tilted;
    }
    if (std::hypot(position.vx_mps, position.vy_mps) > config_.drop_check.max_speed_mps) {
        return CheckReason::moving;
    }
    if (agl && *agl > config_.drop_check.drop_max_height_m) {
        return CheckReason::too_high;
    }
    if (agl && (*agl < config_.limits.min_distance_m || !sees_zone_and_ring(*agl, attitude))) {
        return CheckReason::too_low;
    }
    return terrain::evaluate(grid, config_);
}

// Z＋外圈的四個角 (±(Zw/2 + r), ±(Zw/2 + r))、深度 agl，用 §8.5 的公式投影到深度影像，都要在畫面裡（§7）
bool DecisionCore::sees_zone_and_ring(double agl, const Attitude& attitude) const {
    const Tilt tilt(attitude);
    const Vec3 o = tilt.to_horizontal(config_.camera.t_cam);
    const Intrinsics& k = config_.camera.depth;
    const double a = config_.zone.width_m / 2.0 + config_.zone.ring_width_m;
    for (const double x : {-a, a}) {
        for (const double y : {-a, a}) {
            const auto [u, v, z] = to_image(tilt, o, x, y, agl, k);
            if (!(z > 0.0 && u >= 0.0 && u < k.width && v >= 0.0 && v < k.height)) {
                return false;
            }
        }
    }
    return true;
}

// 收進確認中的一幀；同一個 frame_id 只算一次。收滿時照 §7 合併
std::optional<DropCheck> DecisionCore::collect(const DepthFrame& frame, std::optional<CheckReason> reason) {
    if (!check_) {
        return std::nullopt;
    }
    std::vector<FrameCheck>& frames = check_->frames;
    if (std::any_of(frames.begin(), frames.end(),
                    [&](const FrameCheck& f) { return f.frame_id == frame.frame_id; })) {
        return std::nullopt;
    }
    frames.push_back({frame.frame_id, reason});
    if (frames.size() < static_cast<std::size_t>(config_.drop_check.frames)) {
        return std::nullopt;
    }
    // §7：合格幀數 ≥ min_pass 就合格；否則取最多的原因，平手時取排前面的（CheckReason 的順序）
    DropCheck result{check_->request_id, frame.timestamp_ms, true, std::nullopt, {}, frames};
    const std::map<CheckReason, int> counts = count_frame_reasons(frames);
    const auto passed = std::count_if(frames.begin(), frames.end(), [](const FrameCheck& f) { return !f.reason; });
    if (passed < config_.drop_check.min_pass) {
        result.ok = false;
        result.counts = counts;
        const auto most = std::max_element(counts.begin(), counts.end(),
                                           [](const auto& a, const auto& b) { return a.second < b.second; });
        result.reason = most->first;
    }
    check_.reset();
    return result;
}

std::optional<DropCheck> DecisionCore::settle_check(Now now) {
    if (!check_) {
        return std::nullopt;
    }
    std::optional<CheckReason> reason;
    switch (state(now)) {
        case DataState::no_depth: reason = CheckReason::no_depth; break;
        case DataState::no_px4: reason = CheckReason::no_px4; break;
        case DataState::ok:
            if (now >= check_->deadline) {
                reason = CheckReason::no_depth;  // 期限到了還沒收滿（§7）
            }
            break;
    }
    if (!reason) {
        return std::nullopt;
    }
    // counts 是已收的幀
    DropCheck result{check_->request_id, last_frame_timestamp_, false, reason, count_frame_reasons(check_->frames),
                     check_->frames};
    check_.reset();
    return result;
}

Results DecisionCore::on_tick(Now now) {
    std::optional<DropCheck> expired = settle_check(now);
    const DataState now_state = state(now);
    if (now_state != DataState::ok) {
        return with_height({std::nullopt, now_state}, expired);
    }
    return with_check(expired);
}

// 依序 no_depth → no_px4 → ok（§9.2 heartbeat）
DataState DecisionCore::state(Now now) const {
    const auto max_age = std::chrono::milliseconds(config_.timing.data_max_age_ms);
    const auto stale = [&](const std::optional<Now>& at) { return !at || now - *at > max_age; };
    if (stale(depth_at_)) {
        return DataState::no_depth;
    }
    if (stale(attitude_at_) || stale(position_at_)) {
        return DataState::no_px4;
    }
    return DataState::ok;
}

}  // namespace dev_board
