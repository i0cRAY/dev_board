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

// 同一來源的時間比上一筆小這麼多以上就是 sim time 倒退（§5）
constexpr std::uint64_t kRollbackMs = 1000;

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

// 夾住時間 t 的前後兩筆，t = before + a·(after − before)。剛好相等、或直接用最後一筆時 before、after 是同一筆
template <class Sample>
struct Bracket {
    const Sample* before;
    const Sample* after;
    double a;
};

// 一路 PX4 對幀時間的結果（§5 第 2 步）
enum class Fit {
    found,    // 夾得住，或直接用最後一筆
    wait,     // 後一筆還沒到，還要等
    missing,  // 內插不到
    early,    // 比緩衝區最舊的還早：丟掉這一幀
};

template <class Sample>
struct Lookup {
    Fit fit;
    Bracket<Sample> bracket;  // found 時才有意義
};

// 後一筆還沒到時，等了 waited 之後最後一筆跟 t 差 ≤ max_ms 就直接用，再大就是 missing；
// 前後兩筆的間距 > max_ms 也是 missing
template <class Sample>
Lookup<Sample> bracket(const std::vector<Sample>& buffer, std::int64_t t, bool waited, std::int64_t max_ms) {
    const auto after = std::find_if(buffer.begin(), buffer.end(), [t](const Sample& s) {
        return static_cast<std::int64_t>(s.time_boot_ms) >= t;
    });
    if (after == buffer.end()) {
        if (!waited) {
            return {Fit::wait, {}};
        }
        if (!buffer.empty() && t - static_cast<std::int64_t>(buffer.back().time_boot_ms) <= max_ms) {
            return {Fit::found, {&buffer.back(), &buffer.back(), 0.0}};
        }
        return {Fit::missing, {}};
    }
    if (static_cast<std::int64_t>(after->time_boot_ms) == t) {
        return {Fit::found, {&*after, &*after, 0.0}};
    }
    if (after == buffer.begin()) {
        return {Fit::early, {}};
    }
    const Sample& before = *(after - 1);
    if (static_cast<std::int64_t>(after->time_boot_ms - before.time_boot_ms) > max_ms) {
        return {Fit::missing, {}};  // 前後兩筆的間距太大：PX4 斷過線，中間的晃動看不出來
    }
    const double a = static_cast<double>(t - static_cast<std::int64_t>(before.time_boot_ms)) /
                     static_cast<double>(after->time_boot_ms - before.time_boot_ms);
    return {Fit::found, {&before, &*after, a}};
}

double lerp(double from, double to, double a) { return from + a * (to - from); }

// 只有確認結果（可能是空的）的事件結果
Results with_check(std::optional<DropCheck> check) {
    Results results;
    results.drop_check = std::move(check);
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
    Results results = with_check(settle_check(now));
    // 任一個角度超過 ±kMaxAngle（含 NaN、inf）整筆不收：進到後面會變成未定義的浮點數轉整數，
    // 很大的有限值內插時也會溢位
    if (std::abs(attitude.roll) <= kMaxAngle && std::abs(attitude.pitch) <= kMaxAngle &&
        std::abs(attitude.yaw) <= kMaxAngle) {
        see_source_time(px4_time_, attitude.time_boot_ms);
        remember(attitudes_, attitude, config_.timing.px4_buffer_ms);
        attitude_at_ = now;
        see_sim_time(attitude.time_boot_ms);
    }
    finish(now, results);
    return results;
}

Results DecisionCore::on_position(const Position& position, Now now) {
    Results results = with_check(settle_check(now));
    // 任一個值不是有限值整筆不收：內插出 NaN 時 moving 的比較不成立，在移動也會判合格；
    // 推薦點的世界座標也會是 NaN
    if (std::isfinite(position.north_m) && std::isfinite(position.east_m) && std::isfinite(position.down_m) &&
        std::isfinite(position.vx_mps) && std::isfinite(position.vy_mps)) {
        see_source_time(px4_time_, position.time_boot_ms);
        remember(positions_, position, config_.timing.px4_buffer_ms);
        position_at_ = now;
        see_sim_time(position.time_boot_ms);
    }
    finish(now, results);
    return results;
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
    Results results = with_check(settle_check(now));
    see_source_time(depth_time_, frame.timestamp_ms);
    if (!usable_at_) {
        usable_at_ = now;  // 連續沒有能用的幀從第一幀算起
    }
    // 深度停過（過期）再恢復：停之前判成不能用的幀不算到恢復之後
    if (stale(depth_at_, now)) {
        unusable_ = Unusable::none;
    }
    depth_at_ = now;
    last_frame_timestamp_ = frame.timestamp_ms;
    see_sim_time(frame.timestamp_ms);
    // 先判已經能判的幀，排在後面的那一幀才不會在輪到它之前就被這一幀擠掉
    advance(now, results);
    // 等待中的幀不會被取代，它後面只留最新的一幀。推薦在等的那一幀被擠掉時改等擠掉它的這一幀（§8.1）
    if (queued_ && pending_suggestion_ && pending_suggestion_->from == queued_->seq) {
        pending_suggestion_->from = frames_received_ + 1;
    }
    (waiting_ ? queued_ : waiting_) = ArrivedFrame{frame, now, ++frames_received_};
    finish(now, results);
    const DataState age = freshness(now);
    if (!results.height && age != DataState::ok) {
        results.height = Height{std::nullopt, age};
    }
    return results;
}

// 每個事件的最後：處理等待內插的幀，再看收幀中的確認和等待中的推薦有沒有結果
void DecisionCore::finish(Now now, Results& results) {
    advance(now, results);
    // 這個事件已經回了一個確認（新請求取代前先回舊的）時，新的那個留到下一個事件再回
    if (!results.drop_check) {
        results.drop_check = settle_check(now);
    }
    if (std::optional<DropSuggestion> suggestion = settle_suggestion(now)) {
        results.drop_suggestion = std::move(suggestion);
    }
}

// §5 第 2 步：依序處理等待中的幀和它後面的那一幀，直到還要等或都處理完
void DecisionCore::advance(Now now, Results& results) {
    while (waiting_ && resolve(now, results)) {
        waiting_ = std::move(queued_);
        queued_.reset();
    }
}

// 等待中的幀：姿態和位置都夾得住時才算能用。還要等時回 false
bool DecisionCore::resolve(Now now, Results& results) {
    const std::int64_t t = static_cast<std::int64_t>(waiting_->frame.timestamp_ms);
    const std::int64_t max_ms = config_.timing.interpolation_max_ms;
    const bool waited = now - waiting_->arrived >= std::chrono::milliseconds(max_ms);
    const Lookup<Attitude> attitude = bracket(attitudes_, t, waited, max_ms);
    const Lookup<Position> position = bracket(positions_, t, waited, max_ms);
    if (attitude.fit == Fit::early || position.fit == Fit::early) {
        if (unusable_ == Unusable::none) {
            unusable_ = Unusable::dropped;
        }
        return true;  // 丟掉，等下一幀
    }
    // 過期的資料不拿來算任何結果，即使夾得住這一幀（§5「資料過期」）：深度優先，內插不到也是 no_depth
    if (stale(depth_at_, now)) {
        results.height = Height{std::nullopt, DataState::no_depth};
        return true;
    }
    if (attitude.fit == Fit::missing || position.fit == Fit::missing) {
        // 內插不到：這一幀的高度是 no_px4，確認也回 no_px4（§5 的表）
        unusable_ = Unusable::failed;
        results.height = Height{std::nullopt, DataState::no_px4};
        return true;
    }
    if (attitude.fit == Fit::wait || position.fit == Fit::wait) {
        return false;
    }
    if (px4_stale(now)) {
        results.height = Height{std::nullopt, DataState::no_px4};
        return true;
    }
    const DepthFrame& frame = waiting_->frame;
    usable_at_ = std::max(*usable_at_, waiting_->arrived);
    unusable_ = Unusable::none;
    const Attitude& a1 = *attitude.bracket.before;
    const Attitude& a2 = *attitude.bracket.after;
    const Position& p1 = *position.bracket.before;
    const Position& p2 = *position.bracket.after;
    const double attitude_a = attitude.bracket.a;
    const double position_a = position.bracket.a;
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
    latest_ = UsableFrame{frame, at_frame, position_at_frame, waiting_->seq};
    const terrain::Grid grid = project(frame, at_frame, terrain::cells_to_ring_edge(config_) + 1);
    const std::optional<double> height = terrain::zone_depth(grid, config_.zone.width_cells);
    if (check_) {
        if (std::optional<DropCheck> check = collect(*waiting_, check_frame(grid, height, at_frame, position_at_frame))) {
            // §7 自動排除：地形的原因才加入，Z 中心就是機身正下方（最後一幀）
            if (check->reason && terrain::is_terrain(*check->reason)) {
                excluded_.push_back({{position_at_frame.north_m, position_at_frame.east_m}, frame.timestamp_ms});
            }
            results.drop_check = std::move(check);
        }
    }
    results.height = Height{height, DataState::ok};
    return true;
}

Results DecisionCore::on_check_request(const CheckRequest& request, Now now) {
    Results results = with_check(settle_check(now));
    // 只跟等待中的確認比：比它小或相同（重送）的不取代它（05 的決定 O1）
    if (!check_ || request.request_id > check_->request_id) {
        check_ = PendingCheck{request.request_id, now + std::chrono::milliseconds(config_.drop_check.max_wait_ms),
                              frames_received_, {}};
    }
    // 資料過期時馬上回（§5）
    finish(now, results);
    return results;
}

Results DecisionCore::on_suggest_request(const SuggestRequest& request, Now now) {
    Results results = with_check(settle_check(now));
    // §8.8：先排除上一次推薦的點，再做前置檢查
    if (request.exclude_last && last_suggested_) {
        excluded_.push_back({*last_suggested_, *sim_time_ms_});
        last_suggested_.reset();
    }
    // §8.1：用最新一幀，它不能用就等之後第一個能用的幀。最後一個能用的幀一定在請求之前收到，
    // 所以最多等 data_max_age_ms 就會因為「連續沒有能用的幀」回 no_px4；
    // 那時請求時的最新一幀還沒判出來的話再等它的結果。它被擠掉就改等擠掉它的那一幀，
    // 所以最多等到請求後約 2 × interpolation_max_ms
    pending_suggestion_ = PendingSuggestion{request, frames_received_};
    finish(now, results);
    return results;
}

// 等待中的推薦：資料過期馬上回；最新一幀（或之後的幀）能用了就算
std::optional<DropSuggestion> DecisionCore::settle_suggestion(Now now) {
    if (!pending_suggestion_) {
        return std::nullopt;
    }
    const SuggestRequest request = pending_suggestion_->request;
    std::optional<SuggestReason> reason;
    switch (freshness(now)) {
        case DataState::no_depth: reason = SuggestReason::no_depth; break;
        case DataState::no_px4:
            // §8.1：請求時的最新一幀還在等內插就等它的結果（最多到它收到後 interpolation_max_ms）。PX4 本身過期時不等
            if (!px4_stale(now) && unresolved(pending_suggestion_->from)) {
                return std::nullopt;
            }
            reason = SuggestReason::no_px4;
            break;
        case DataState::ok:
            if (!latest_ || latest_->seq < pending_suggestion_->from) {
                return std::nullopt;
            }
            break;
    }
    pending_suggestion_.reset();
    if (reason) {
        DropSuggestion result{request.request_id, last_frame_timestamp_, false, std::nullopt, reason, {}, {}};
        result.counts = search::count_reasons({});
        return result;
    }
    forget_expired_exclusions();
    DropSuggestion result = suggest(request);
    if (result.ok) {
        last_suggested_ = WorldPoint{result.point->north_m, result.point->east_m};
    }
    return result;
}

bool DecisionCore::unresolved(std::uint64_t seq) const {
    return (waiting_ && waiting_->seq == seq) || (queued_ && queued_->seq == seq);
}

void DecisionCore::see_source_time(std::optional<std::uint64_t>& previous, std::uint64_t time_ms) {
    // 先確定 previous ≥ 1 秒再減，uint64 整個範圍都不會繞回（B-6，M1 review A-1）
    if (previous && *previous >= kRollbackMs && time_ms <= *previous - kRollbackMs) {
        roll_back(time_ms);
    }
    previous = time_ms;
}

// §5 sim time 倒退：世界座標的原點可能已經改變，丟掉舊時間軸的東西。確認的期限不變。
// 另一個來源的上一筆也改成這個時間：它接著送來的新時間軸不會再觸發一次，把剛收到的又清掉
void DecisionCore::roll_back(std::uint64_t time_ms) {
    attitudes_.clear();
    positions_.clear();
    excluded_.clear();
    last_suggested_.reset();
    waiting_.reset();
    queued_.reset();
    latest_.reset();
    if (check_) {
        check_->frames.clear();
    }
    sim_time_ms_.reset();
    depth_time_ = time_ms;
    px4_time_ = time_ms;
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

// §8.2～8.6：用 latest_（資料沒有過期）
DropSuggestion DecisionCore::suggest(const SuggestRequest& request) const {
    DropSuggestion result{request.request_id, latest_->frame.timestamp_ms, false, std::nullopt, std::nullopt, {}, {}};
    const auto fail = [&](SuggestReason reason) {
        result.reason = reason;
        result.counts = search::count_reasons({});
        return result;
    };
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
std::optional<DropCheck> DecisionCore::collect(const ArrivedFrame& arrived, std::optional<CheckReason> reason) {
    if (!check_ || arrived.seq <= check_->after) {
        return std::nullopt;
    }
    const DepthFrame& frame = arrived.frame;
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
    Results results = with_check(settle_check(now));
    finish(now, results);
    const DataState now_state = state(now);
    if (now_state != DataState::ok) {
        results.height = Height{std::nullopt, now_state};
    }
    return results;
}

// 依序 no_depth → no_px4 → ok（§9.2 heartbeat）
DataState DecisionCore::state(Now now) const {
    const DataState age = freshness(now);
    if (age == DataState::ok && unusable_ == Unusable::failed) {
        return DataState::no_px4;
    }
    return age;
}

bool DecisionCore::px4_stale(Now now) const { return stale(attitude_at_, now) || stale(position_at_, now); }

bool DecisionCore::stale(const std::optional<Now>& at, Now now) const {
    return !at || now - *at > std::chrono::milliseconds(config_.timing.data_max_age_ms);
}

DataState DecisionCore::freshness(Now now) const {
    if (stale(depth_at_, now)) {
        return DataState::no_depth;
    }
    // 連續 data_max_age_ms 沒有能用的幀（§5 第 2 步）：這段時間收到的幀真的判成不能用才算。
    // 只是沒收到幀是深度的問題，還在等內插的幀不算（推薦另外等請求時的最新一幀，見 settle_suggestion）
    if (px4_stale(now) || (unusable_ != Unusable::none && stale(usable_at_, now))) {
        return DataState::no_px4;
    }
    return DataState::ok;
}

}  // namespace dev_board
