#include "core/search.h"

#include <array>
#include <set>
#include <utility>

namespace dev_board::search {
namespace {

// 格子 [x0, x1) × [y0, y1) 都至少有一個點（有效或無效）
bool all_have_points(const terrain::Grid& grid, int x0, int x1, int y0, int y1) {
    for (int ix = x0; ix < x1; ++ix) {
        for (int iy = y0; iy < y1; ++iy) {
            const terrain::Cell& cell = grid.at(ix, iy);
            if (cell.valid + cell.invalid == 0) {
                return false;
            }
        }
    }
    return true;
}

}  // namespace

std::vector<PlaceCheck> places(const terrain::Grid& grid, const Config& config,
                               const std::function<bool(int, int)>& excluded) {
    const int zone_cells = config.zone.width_cells;
    const int zr = terrain::cells_to_ring_edge(config);
    std::vector<PlaceCheck> result;
    // Z＋外圈要整個在細格的範圍裡，範圍外都是 0 個點
    for (int cx = grid.x_begin() + zr; cx <= grid.x_end() - zr; ++cx) {
        for (int cy = grid.y_begin() + zr; cy <= grid.y_end() - zr; ++cy) {
            if (!all_have_points(grid, cx - zr, cx + zr, cy - zr, cy + zr)) {
                continue;
            }
            // 外圈外面一格：外框 2·zr + 2 格都有點，裡面的 Z＋外圈上面已經確定有點
            const bool outer_seen = all_have_points(grid, cx - zr - 1, cx + zr + 1, cy - zr - 1, cy + zr + 1);
            PlaceCheck place{cx, cy, std::nullopt, outer_seen};
            const std::optional<double> depth = terrain::zone_depth(grid, zone_cells, {cx, cy});
            if (depth && *depth > config.suggest.max_distance_m) {
                place.reason = SuggestReason::too_high;
            } else if (excluded(cx, cy)) {
                place.reason = SuggestReason::excluded;
            } else if (const std::optional<CheckReason> reason = terrain::evaluate(grid, config, {cx, cy})) {
                place.reason = *reason == CheckReason::invalid_depth ? SuggestReason::invalid_depth
                                                                     : SuggestReason::terrain;
            }
            result.push_back(place);
        }
    }
    return result;
}

std::optional<std::size_t> choose(const std::vector<PlaceCheck>& places, int rings) {
    std::set<std::pair<int, int>> passed;
    for (const PlaceCheck& p : places) {
        if (!p.reason) {
            passed.emplace(p.forward_cells, p.right_cells);
        }
    }
    std::optional<std::size_t> best;
    int best_margin = -1;
    long best_distance = 0;
    for (std::size_t i = 0; i < places.size(); ++i) {
        const PlaceCheck& p = places[i];
        if (p.reason) {
            continue;
        }
        // 周圍 rings 圈合格的數量。自己也數進去：候選位置都合格，只是每個都多 1，選的結果相同
        int margin = 0;
        for (int dx = -rings; dx <= rings; ++dx) {
            for (int dy = -rings; dy <= rings; ++dy) {
                margin += static_cast<int>(passed.count({p.forward_cells + dx, p.right_cells + dy}));
            }
        }
        // 距離用格數的整數平方比較，PC 和 H1V1 才會選到同一點
        const long distance = static_cast<long>(p.forward_cells) * p.forward_cells +
                              static_cast<long>(p.right_cells) * p.right_cells;
        if (margin > best_margin || (margin == best_margin && distance < best_distance)) {
            best = i;
            best_margin = margin;
            best_distance = distance;
        }
    }
    return best;
}

std::map<SuggestReason, int> count_reasons(const std::vector<PlaceCheck>& places) {
    std::map<SuggestReason, int> counts{{SuggestReason::too_high, 0},
                                        {SuggestReason::invalid_depth, 0},
                                        {SuggestReason::terrain, 0},
                                        {SuggestReason::excluded, 0}};
    for (const PlaceCheck& p : places) {
        if (p.reason) {
            ++counts[*p.reason];
        }
    }
    return counts;
}

SuggestReason most_common(const std::map<SuggestReason, int>& counts) {
    constexpr std::array<SuggestReason, 4> order{SuggestReason::terrain, SuggestReason::invalid_depth,
                                                 SuggestReason::too_high, SuggestReason::excluded};
    SuggestReason most = SuggestReason::invalid_depth;
    int most_count = 0;
    for (const SuggestReason reason : order) {
        const auto it = counts.find(reason);
        if (it != counts.end() && it->second > most_count) {
            most = reason;
            most_count = it->second;
        }
    }
    return most;
}

}  // namespace dev_board::search
