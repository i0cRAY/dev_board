#pragma once

#include <optional>
#include <vector>

#include "core/config.h"
#include "core/decision_core.h"

// 判斷核心內部用：細格和 evaluate（dev_board_spec.md §5 第 6、7 步、§6.2）。不是公開介面
namespace dev_board::terrain {

// 一個細格的點，x、y 是水平座標系（公尺），h 往上為正
struct Cell {
    int valid = 0;
    int invalid = 0;
    // 有效點的 Moments（§5 第 6 步）
    double sum_x = 0.0;
    double sum_y = 0.0;
    double sum_h = 0.0;
    double sum_xx = 0.0;
    double sum_xy = 0.0;
    double sum_yy = 0.0;
    double sum_xh = 0.0;
    double sum_yh = 0.0;
    double sum_hh = 0.0;
    std::vector<double> heights;  // 有效點的 h，finish() 算完 h20 就清掉
    double h20 = 0.0;             // 有效點 h 的第 low_percentile 百分位（§5 第 6 步），finish() 之後才有
};

// 水平座標系的細格。格子 (ix, iy) 是 ix·s ≤ x < (ix + 1)·s、iy·s ≤ y < (iy + 1)·s，
// x_begin ≤ ix < x_end、y_begin ≤ iy < y_end
class Grid {
public:
    Grid(int x_begin, int x_end, int y_begin, int y_end, double cell_size);

    int x_begin() const { return x_begin_; }
    int x_end() const { return x_end_; }
    int y_begin() const { return y_begin_; }
    int y_end() const { return y_end_; }
    double cell_size() const { return cell_size_; }
    // 範圍外是 0 個點的格子
    const Cell& at(int ix, int iy) const;

    // 落在範圍外（含 NaN、inf）的點不收
    void add_valid(double x, double y, double h);
    void add_invalid(double x, double y);
    // 點都放完之後呼叫一次：每格算 h20，推薦和 drop_check 共用（§5 第 6 步）
    void finish(double low_percentile);

private:
    Cell* find(double x, double y);

    int x_begin_;
    int x_end_;
    int y_begin_;
    int y_end_;
    double cell_size_;
    std::vector<Cell> cells_;
};

// 偶數個時取中間兩個的平均（§6.1、§6.2）。不整個排序：一幀有上萬個點
double median(std::vector<double> values);

// Z 中心到外圈外緣的格數
inline int cells_to_ring_edge(const Config& config) { return config.zone.width_cells / 2 + config.zone.ring_cells; }

// 中心在格點 (cx·s, cy·s) 的 Z：每邊 zone_cells 格，cx − zone_cells/2 ≤ ix < cx + zone_cells/2，iy 同理
struct Zone {
    int cx;
    int cy;
};

// §6.1：Z 裡有高度的細格（有效點 ≥ 1）的平均高度取中位數，取負號；不到一半時量不到。
// Z 在正下方時是 agl，在搜尋位置時是 depth_m（§8.5）
std::optional<double> zone_depth(const Grid& grid, int zone_cells, Zone zone = {0, 0});

// Z 和它的外圈，回傳空的代表合格（§6.2）；0 個點的格子算 UNKNOWN（§7）
std::optional<CheckReason> evaluate(const Grid& grid, const Config& config, Zone zone = {0, 0});

// 地面本身的原因：hole、rough、slope。推薦把它們算成 terrain（§8.6），drop_check 判到時加入排除清單（§7）
inline bool is_terrain(CheckReason reason) {
    return reason == CheckReason::hole || reason == CheckReason::rough || reason == CheckReason::slope;
}

}  // namespace dev_board::terrain
