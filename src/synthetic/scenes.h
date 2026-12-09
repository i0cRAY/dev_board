#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "core/config.h"
#include "synthetic/synthetic_depth.h"

// 回放程式用的具名場景（M2 spec Q4）：對應 manual-tests 的 2.3～2.5、2.15～2.21。開發板主程式不連結。
namespace dev_board::synthetic {

// 一種深度幀的內容：場景＋降採樣後改成 0 的區域
struct SceneVariant {
    Scene scene;
    Options options;
};

// 機身停在 pose；深度幀依序送 variants[cycle[0]]、variants[cycle[1]]…，送完從頭再來。
// 序列是循環的，所以確認不管從哪一幀開始收，連續 cycle.size() 幀裡每一種出現的次數都一樣
struct NamedScene {
    Pose pose;
    std::vector<SceneVariant> variants;
    std::vector<std::size_t> cycle;
};

// 所有場景的名字，照 manual-tests 的順序
const std::vector<std::string>& scene_names();

// 照設定檔的相機內參展開名字對應的場景，沒有這個名字回空的
std::optional<NamedScene> find_scene(const std::string& name, const Config::Camera& camera);

// 每個 variants 合成一張降採樣後的深度（公釐），順序跟 variants 一樣。相機或場景不合理時丟 std::invalid_argument
// （見 synthesize_depth）
std::vector<std::vector<std::uint16_t>> synthesize_variants(const NamedScene& scene, const Config::Camera& camera);

}  // namespace dev_board::synthetic
