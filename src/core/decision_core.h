#pragma once

#include <chrono>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>

#include "core/config.h"

namespace dev_board {

namespace terrain {
class Grid;
}

// 本機單調時鐘的「現在」。核心不讀時鐘，每個事件由呼叫端帶進來。
using Now = std::chrono::steady_clock::time_point;

// MAVLink ATTITUDE（rad）
struct Attitude {
    std::uint32_t time_boot_ms;
    double roll;
    double pitch;
    double yaw;
};

// MAVLink LOCAL_POSITION_NED（公尺、公尺/秒）
struct Position {
    std::uint32_t time_boot_ms;
    double north_m;
    double east_m;
    double down_m;
    double vx_mps;
    double vy_mps;
};

// 降採樣後的深度幀，逐列排列的公釐，0 = 無效（dev_board_spec.md §4）
struct DepthFrame {
    std::uint32_t frame_id;
    std::uint64_t timestamp_ms;  // Gazebo sim time，跟 time_boot_ms 同一個零點
    int width;
    int height;
    std::vector<std::uint16_t> depth_mm;
};

// 資料狀態，判法同 §9.2 heartbeat 的 state
enum class DataState { ok, no_depth, no_px4 };

// §9.2 `height` 的 payload，另外帶資料狀態
struct Height {
    std::optional<double> agl;  // 公尺；量不到或資料不能用時是空的
    DataState state;
};

// §9.2 `check_request` 的 payload
struct CheckRequest {
    std::uint32_t request_id;
};

// §7 drop_check 不合格的原因。hole～moving 是一幀的原因，依平手時的優先順序排；
// no_depth、no_px4 只會是整個確認的原因（資料過期、1.5 秒內收不滿幀）
enum class CheckReason { hole, rough, slope, invalid_depth, too_low, too_high, tilted, moving, no_depth, no_px4 };

// 一幀的判斷（診斷資料，不進 JSON）
struct FrameCheck {
    std::uint32_t frame_id;
    std::optional<CheckReason> reason;  // 空的 = 合格
};

// §9.2 `drop_check` 的 payload，另外附每一幀的判斷
struct DropCheck {
    std::uint32_t request_id;
    std::optional<std::uint64_t> frame_timestamp;  // 最後一幀的 sim time；從沒收過深度幀是空的
    bool ok;
    std::optional<CheckReason> reason;      // 合格時是空的
    std::map<CheckReason, int> counts;      // 只列出現過的原因；合格時是空的
    std::vector<FrameCheck> frames;
};

// §9.2 `suggest_request` 的 payload
struct SuggestRequest {
    std::uint32_t request_id;
    bool exclude_last = false;  // 「換一個」：先排除上一次推薦的點（§8.8）
};

// §8.6 推薦找不到的原因，依 §9.2 的順序
enum class SuggestReason { no_depth, no_px4, tilted, too_low, too_high, invalid_depth, terrain, excluded };

// 推薦點（§8.5）。forward、right 是 Z 中心相對正下方的水平位移
struct DropPoint {
    int pixel_u;  // RGB 畫面，無條件捨去
    int pixel_v;
    double forward_m;
    double right_m;
    double north_m;  // 機身中心要飛到的世界座標
    double east_m;
    double down_m;  // 該點地面的 NED 高度
    double depth_m;  // 相機到該點地面的垂直距離
    std::optional<double> height_diff_m;  // agl − depth_m；正下方量不到時是空的
};

// 一個搜尋位置的判斷（診斷資料，不進 JSON）。Z＋外圈有 0 個點的格子的位置不列
struct PlaceCheck {
    int forward_cells;  // Z 中心在 (forward_cells·s, right_cells·s)
    int right_cells;
    std::optional<SuggestReason> reason;  // 空的 = 合格；否則是 too_high、invalid_depth、terrain 或 excluded
    bool outer_seen;  // 外圈外面一格也都有點（誤擋只算這種位置）
};

// §9.2 `drop_suggestion` 的 payload，另外附每個搜尋位置的判斷
struct DropSuggestion {
    std::uint32_t request_id;
    std::optional<std::uint64_t> frame_timestamp;  // 判斷所用那一幀；從沒收過深度幀是空的
    bool ok;
    std::optional<DropPoint> point;          // 找到時才有
    std::optional<SuggestReason> reason;     // 找到時是空的
    std::map<SuggestReason, int> counts;     // 找不到時固定列 too_high、invalid_depth、terrain、excluded
    std::vector<PlaceCheck> places;
};

// 一個事件這次產生的結果，可能都是空的
struct Results {
    std::optional<Height> height;
    std::optional<DropCheck> drop_check;
    std::optional<DropSuggestion> drop_suggestion;
};

// 判斷核心：餵事件，拿結果。不開執行緒、不讀時鐘、不碰網路，也不保證可以多執行緒同時呼叫。
// 每個事件先檢查收幀中的確認：資料過期（深度幀、姿態或位置最後收到超過 timing.data_max_age_ms）就回
// no_depth／no_px4，期限（drop_check.max_wait_ms，從收到請求的 now 算起）到了就回 no_depth（§5、§7）
class DecisionCore {
public:
    explicit DecisionCore(const Config& config);

    Results on_attitude(const Attitude& attitude, Now now);
    Results on_position(const Position& position, Now now);
    // 尺寸跟 config.camera.depth 不同、或 depth_mm 的長度不是 width × height 時丟 std::invalid_argument
    Results on_depth(const DepthFrame& frame, Now now);
    // 投放前確認：用之後收到的 drop_check.frames 個不同 frame_id 的幀檢查正下方（§7）。
    // 收幀途中只有更大的 request_id 會取代等待中的確認；比它小或相同（重送）的不理。
    // 已算完的請求重送會重新確認：去重和結果快取由呼叫端（M2）負責。
    // 判 slope、hole、rough 時把 Z 中心的世界座標加入排除清單（§7、§8.8）。資料過期時馬上回 no_depth／no_px4
    Results on_check_request(const CheckRequest& request, Now now);
    // 推薦投放點：用最新一幀找最近、而且周圍也合格、不在排除清單裡的位置（§8）。
    // exclude_last 先排除上一次推薦的點再做前置檢查；重送同一個 request_id 也會再排除，去重由呼叫端（M2）負責
    Results on_suggest_request(const SuggestRequest& request, Now now);
    // 時間前進。資料狀態不是 ok 時回傳空的高度
    Results on_tick(Now now);

private:
    // §5 第 3～7 步：把一幀放進細格。half 有值時只建正下方每邊 2·half 格，沒有值時涵蓋整幀的落點，
    // 但不超過水平 2·far_m
    terrain::Grid project(const DepthFrame& frame, const Attitude& attitude, std::optional<int> half) const;
    DropSuggestion suggest(const SuggestRequest& request, Now now) const;
    // 依序 no_depth → no_px4 → ok（§5「資料過期」、§9.2 heartbeat）
    DataState state(Now now) const;
    // 收幀中的確認遇到資料過期（§5）或期限到了（§7）就回報
    std::optional<DropCheck> settle_check(Now now);
    // 一幀的 agl（量不到是空的），姿態、速度都是內插到幀時間的值
    std::optional<CheckReason> check_frame(const terrain::Grid& grid, std::optional<double> agl,
                                           const Attitude& attitude, const Position& position) const;
    bool sees_zone_and_ring(double agl, const Attitude& attitude) const;
    std::optional<DropCheck> collect(const DepthFrame& frame, std::optional<CheckReason> reason);

    // 收幀中的確認
    struct PendingCheck {
        std::uint32_t request_id;
        Now deadline;
        std::vector<FrameCheck> frames;
    };

    // 最新一幀，連同內插到幀時間的姿態和位置。最新一幀不能用時是空的
    struct UsableFrame {
        DepthFrame frame;
        Attitude attitude;
        Position position;
    };

    // 水平的世界座標
    struct WorldPoint {
        double north_m;
        double east_m;
    };

    // 排除清單的一筆：加入時的 sim time 過了 suggest.exclude_expire_ms 就移除
    struct Exclusion {
        WorldPoint point;
        std::uint64_t added_ms;
    };

    // 機身中心在 position、機頭朝 yaw 時，水平位移 (forward, right) 的世界座標（§8.8）
    static WorldPoint to_world(const Position& position, double yaw, double forward_m, double right_m);
    // 記下收到的 sim time
    void see_sim_time(std::uint64_t time_ms);
    // 移除排除清單裡到期的
    void forget_expired_exclusions();

    Config config_;
    std::vector<double> ray_x_;  // 反投影查表 (u + 0.5 − cx) / fx
    std::vector<double> ray_y_;  // (v + 0.5 − cy) / fy
    std::optional<Now> depth_at_;  // 最後收到深度幀、姿態、位置的本機時間
    std::optional<Now> attitude_at_;
    std::optional<Now> position_at_;
    std::optional<std::uint64_t> last_frame_timestamp_;  // 最後收到的深度幀的 sim time
    std::vector<Attitude> attitudes_;  // 依 time_boot_ms 排好，留最近 px4_buffer_ms
    std::vector<Position> positions_;
    std::optional<PendingCheck> check_;
    std::optional<UsableFrame> latest_;
    std::optional<std::uint64_t> sim_time_ms_;  // 最後已知的 sim time：收過的深度幀和 PX4 訊息裡最大的
    std::vector<Exclusion> excluded_;  // 排除清單（§8.8）
    std::optional<WorldPoint> last_suggested_;  // 最近一次 ok=true 的推薦點，被排除之後清掉
};

}  // namespace dev_board
