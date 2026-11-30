#pragma once

#include <cstddef>
#include <functional>
#include <map>
#include <optional>
#include <vector>

#include "core/config.h"
#include "core/decision_core.h"
#include "core/terrain.h"

// 判斷核心內部用：推薦的搜尋和選點（dev_board_spec.md §8.3、§8.4、§8.6）。不是公開介面
namespace dev_board::search {

// §8.3：Z 的中心放在每個格點上，依 forward_cells、right_cells 由小到大。
// Z＋外圈有 0 個點的格子的位置不列；depth_m 太遠的是 too_high，excluded(forward_cells, right_cells)
// 成立的是 excluded，其他跑 evaluate
std::vector<PlaceCheck> places(const terrain::Grid& grid, const Config& config,
                               const std::function<bool(int, int)>& excluded);

// §8.4：margin（周圍 rings 圈合格的鄰居數）最大的合格位置，再比離正下方的格數平方，
// 都相同時取 places 裡排前面的。沒有合格的位置時是空的
std::optional<std::size_t> choose(const std::vector<PlaceCheck>& places, int rings);

// §8.6 第 4 步：too_high、invalid_depth、terrain、excluded 的數量，四個都列
std::map<SuggestReason, int> count_reasons(const std::vector<PlaceCheck>& places);

// §8.6 第 4 步：數量最多的原因，平手時 terrain > invalid_depth > too_high > excluded；全部是 0 時 invalid_depth
SuggestReason most_common(const std::map<SuggestReason, int>& counts);

}  // namespace dev_board::search
