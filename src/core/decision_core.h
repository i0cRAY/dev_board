#pragma once

#include <chrono>
#include <cstdint>
#include <map>
#include <optional>
#include <string_view>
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

// enum 轉成 spec 裡的字串（§7、§8.6、§9.2），例如 CheckReason::hole → "hole"。
// log、測試、假 server 都用這一份（CODING_STANDARDS G-3）。回傳的字串是靜態的，不用釋放
std::string_view to_string(CheckReason reason);
std::string_view to_string(SuggestReason reason);
std::string_view to_string(DataState state);

// 一個事件這次產生的結果，可能都是空的
struct Results {
    std::optional<Height> height;
    std::optional<DropCheck> drop_check;
    std::optional<DropSuggestion> drop_suggestion;
};

// 判斷核心：餵事件，拿結果。不開執行緒、不讀時鐘、不碰網路，也不保證可以多執行緒同時呼叫。
// 深度幀要等姿態、位置夾得住它才算（§5 第 2 步）：後一筆還沒到就等，等待中的幀算出來時，結果放在那個事件
// （姿態、位置、tick、…）的回傳裡。每個事件都檢查收幀中的確認：資料過期（§5）就回 no_depth／no_px4，
// 期限（drop_check.max_wait_ms，從收到請求的 now 算起）到了就回 no_depth（§7）。
// 深度幀或 PX4（姿態、位置算同一個來源）的時間比同一來源的上一筆小 1 秒以上時是 sim time 倒退（§5）：
// 清空 PX4 緩衝、排除清單、上一次推薦的點，丟掉等待中的幀、還沒用掉的最新一幀和確認已收的幀
class DecisionCore {
public:
    explicit DecisionCore(const Config& config);

    // roll、pitch、yaw 有一個超過 ±π（多留一點給 float 的誤差；含 NaN、inf）時整筆不收：跟沒收到這一筆一樣
    Results on_attitude(const Attitude& attitude, Now now);
    // 位置、速度（north、east、down、vx、vy）有一個不是有限值時整筆不收：跟沒收到這一筆一樣
    Results on_position(const Position& position, Now now);
    // 姿態、位置還夾不住這一幀時最多等 timing.interpolation_max_ms；等待中的幀不會被取代，
    // 它後面只留最新的一幀。資料過期或內插不到時高度是空的。
    // 尺寸跟 config.camera.depth 不同、或 depth_mm 的長度不是 width × height 時丟 std::invalid_argument
    Results on_depth(const DepthFrame& frame, Now now);
    // 投放前確認：用之後收到的 drop_check.frames 個不同 frame_id 的幀檢查正下方（§7）。丟掉的幀不算。
    // 收幀途中只有更大的 request_id 會取代等待中的確認；比它小或相同（重送）的不理。
    // 已算完的請求重送會重新確認：去重和結果快取由呼叫端（M2）負責。
    // 判 slope、hole、rough 時把 Z 中心的世界座標加入排除清單（§7、§8.8）。
    // 資料過期、或有一幀內插不到時馬上回 no_depth／no_px4（§5 的表）。
    // 例外：等待中的確認已經該回（過期或到期）時，這個事件先回舊的那一個，新的這個的結果在下一個事件回。
    // 所以呼叫端（M2）至少每 timing.interpolation_max_ms 呼叫一次 on_tick
    Results on_check_request(const CheckRequest& request, Now now);
    // 推薦投放點：用最新一幀找最近、而且周圍也合格、不在排除清單裡的位置（§8）。
    // 最新一幀還在等內插、或不能用時，等之後第一個能用的幀（不退回更舊的幀），結果在之後的事件回；
    // 超過 timing.data_max_age_ms 沒有能用的幀就回 no_px4，但請求時的最新一幀還在等內插時先等它的結果（§8.1）。
    // 等待中又收到推薦請求時只回新的那一個。
    // 「最新」「之後」「更舊」都看收到的順序，不看幀時間：請求之後才收到的亂序舊幀（早不到 1 秒，不算倒退）
    // 算之後的幀，能用就拿來回推薦。每一幀用它自己時間的姿態、位置，推薦點的座標不會錯
    // exclude_last 先排除上一次推薦的點再做前置檢查；重送同一個 request_id 也會再排除，去重由呼叫端（M2）負責
    Results on_suggest_request(const SuggestRequest& request, Now now);
    // 時間前進。資料狀態不是 ok 時回傳空的高度（§9.2 heartbeat 的 state 同這個）
    Results on_tick(Now now);

private:
    // 收到的深度幀和收到時的本機時間
    struct ArrivedFrame {
        DepthFrame frame;
        Now arrived;
        std::uint64_t seq;  // 第幾個收到的幀，從 1 起
    };
    // §5 第 3～7 步：把一幀放進細格。half 有值時只建正下方每邊 2·half 格，沒有值時涵蓋整幀的落點，
    // 但不超過水平 2·far_m
    terrain::Grid project(const DepthFrame& frame, const Attitude& attitude, std::optional<int> half) const;
    DropSuggestion suggest(const SuggestRequest& request) const;
    // 等待中的推薦有結果了就回傳
    std::optional<DropSuggestion> settle_suggestion(Now now);
    // 第 seq 個收到的幀還沒判出能不能用：在等內插、或排在等待中的幀後面
    bool unresolved(std::uint64_t seq) const;
    // 姿態或位置沒收過，或最後收到超過 timing.data_max_age_ms
    bool px4_stale(Now now) const;
    // 每個事件的最後：處理等待內插的幀，再看確認和推薦有沒有結果
    void finish(Now now, Results& results);
    // 依序 no_depth → no_px4 → ok（§5「資料過期」、§9.2 heartbeat）。最近處理完的幀內插不到也是 no_px4
    DataState state(Now now) const;
    // 只看資料年齡：深度幀、姿態、位置最後收到，或連續沒有能用的幀，超過 timing.data_max_age_ms 就過期。
    // 「連續沒有能用的幀」要這段時間真的有幀判成不能用才算；深度停過再恢復時，停之前的不能用不算
    DataState freshness(Now now) const;
    // 沒收過，或最後收到超過 timing.data_max_age_ms
    bool stale(const std::optional<Now>& at, Now now) const;
    // 收幀中的確認遇到資料過期（§5）或期限到了（§7）就回報
    std::optional<DropCheck> settle_check(Now now);
    // §5 第 2 步：處理等待內插的幀，能用就算高度、收進確認
    void advance(Now now, Results& results);
    // 處理等待中的那一幀（能用、丟掉或內插不到）；還要等時回 false
    bool resolve(Now now, Results& results);
    // 一幀的 agl（量不到是空的），姿態、速度都是內插到幀時間的值
    std::optional<CheckReason> check_frame(const terrain::Grid& grid, std::optional<double> agl,
                                           const Attitude& attitude, const Position& position) const;
    bool sees_zone_and_ring(double agl, const Attitude& attitude) const;
    std::optional<DropCheck> collect(const ArrivedFrame& arrived, std::optional<CheckReason> reason);

    // 收幀中的確認
    struct PendingCheck {
        std::uint32_t request_id;
        Now deadline;
        std::uint64_t after;  // 只收 seq 比它大的幀：請求之後才收到的
        std::vector<FrameCheck> frames;
    };

    // 最近能用的幀，連同內插到幀時間的姿態和位置
    struct UsableFrame {
        DepthFrame frame;
        Attitude attitude;
        Position position;
        std::uint64_t seq;
    };

    // 等待能用的幀的推薦
    struct PendingSuggestion {
        SuggestRequest request;
        std::uint64_t from;  // 用 seq 不小於它的幀：請求時最新的那一幀或之後的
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
    // 記下一個來源（深度幀或 PX4）收到的時間，比上一筆小 1 秒以上就 roll_back
    void see_source_time(std::optional<std::uint64_t>& previous, std::uint64_t time_ms);
    void roll_back(std::uint64_t time_ms);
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
    std::optional<Now> usable_at_;  // 最後一個能用的幀收到的本機時間；還沒有的話是第一幀
    std::optional<std::uint64_t> last_frame_timestamp_;  // 最後收到的深度幀的 sim time
    std::vector<Attitude> attitudes_;  // 依 time_boot_ms 排好，留最近 px4_buffer_ms
    std::vector<Position> positions_;
    std::optional<PendingCheck> check_;
    std::optional<ArrivedFrame> waiting_;  // 等待內插的幀
    std::optional<ArrivedFrame> queued_;   // 等待中的幀後面最新的一幀
    std::uint64_t frames_received_ = 0;  // 收過幾個深度幀，也是最新一幀的 seq
    std::optional<UsableFrame> latest_;
    std::optional<PendingSuggestion> pending_suggestion_;
    // 最後一個能用的幀之後（或深度停過再恢復之後）判成不能用的幀：有內插不到的是 failed
    // （§5 的表：no_px4），只有比緩衝早被丟掉的是 dropped。兩種都算「沒有能用的幀」
    enum class Unusable { none, dropped, failed };
    Unusable unusable_ = Unusable::none;
    std::optional<std::uint64_t> depth_time_;  // 上一個深度幀、PX4 訊息（姿態或位置）的時間
    std::optional<std::uint64_t> px4_time_;
    std::optional<std::uint64_t> sim_time_ms_;  // 最後已知的 sim time：收過的深度幀和 PX4 訊息裡最大的
    std::vector<Exclusion> excluded_;  // 排除清單（§8.8）
    std::optional<WorldPoint> last_suggested_;  // 最近一次 ok=true 的推薦點，被排除之後清掉
};

}  // namespace dev_board
