#pragma once

#include <optional>
#include <string>

#include "core/decision_core.h"
#include "synthetic/synthetic_depth.h"

// 多個測試檔共用的小工具
namespace test_support {

// 水平停在離平地 height_m 的地方
inline dev_board::synthetic::Pose hover(double height_m) {
    dev_board::synthetic::Pose pose;
    pose.down_m = -height_m;
    return pose;
}

inline std::string name(const std::optional<dev_board::SuggestReason>& reason) {
    using dev_board::SuggestReason;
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

inline std::string name(const std::optional<dev_board::CheckReason>& reason) {
    using dev_board::CheckReason;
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

inline std::string name(dev_board::DataState state) {
    using dev_board::DataState;
    switch (state) {
        case DataState::ok: return "ok";
        case DataState::no_depth: return "no_depth";
        case DataState::no_px4: return "no_px4";
    }
    return "?";
}

}  // namespace test_support
