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

// 原因轉成 spec 的字串，合格（空的）是 "ok"。對應用核心的 to_string（G-3），這裡不再寫一份
inline std::string name(const std::optional<dev_board::SuggestReason>& reason) {
    return reason ? std::string(dev_board::to_string(*reason)) : "ok";
}

inline std::string name(const std::optional<dev_board::CheckReason>& reason) {
    return reason ? std::string(dev_board::to_string(*reason)) : "ok";
}

inline std::string name(dev_board::DataState state) { return std::string(dev_board::to_string(state)); }

}  // namespace test_support
