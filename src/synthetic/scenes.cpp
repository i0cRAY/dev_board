#include "synthetic/scenes.h"

#include <cmath>
#include <utility>

namespace dev_board::synthetic {

namespace {

// 平地離地高度：manual-tests 的 2.2、2.5 用 3 m，2.3、2.4 用 7.5 m；2.15 以後都用 3 m（M2 05 使用者決定 O1）
constexpr double kHoverHeightM = 3.0;
constexpr double kHighHoverHeightM = 7.5;
// 0.5 m 深的坑在 Z 正中央是 hole（§7，跟 M1 的 drop check 測試一樣）
constexpr double kHolePitDepthM = 0.5;
// 11° 的坡超過 max_slope_deg（10°）是 slope（§7）
constexpr double kSlopeDeg = 11.0;
constexpr double kPi = 3.14159265358979323846;
// 確認的幀數（§11 drop_check.frames）。場景表寫的是 10 幀，不跟設定檔連動，改了設定檔要改場景
constexpr std::size_t kCheckFrames = 10;

Pose hover(double height_m) {
    Pose pose;
    pose.down_m = -height_m;
    return pose;
}

// 水平、t_cam = 0、離平地 height_m 時，像素中心落在 x0 ≤ x < x1、y0 ≤ y < y1 的降採樣像素。
// 水平座標系，x 往前（機頭）、y 往右，單位公尺。x(v) = −h·(v + 0.5 − cy)/fy，y(u) = h·(u + 0.5 − cx)/fx
PixelRect pixels_over(const Config::Camera& camera, double height_m, double x0, double x1, double y0, double y1) {
    const Intrinsics& k = camera.depth;
    const int u0 = static_cast<int>(std::ceil(y0 * k.fx / height_m + k.cx - 0.5));
    const int u1 = static_cast<int>(std::ceil(y1 * k.fx / height_m + k.cx - 0.5));
    const int v0 = static_cast<int>(std::floor(k.cy - 0.5 - x1 * k.fy / height_m)) + 1;
    const int v1 = static_cast<int>(std::floor(k.cy - 0.5 - x0 * k.fy / height_m)) + 1;
    return {u0, v0, u1 - u0, v1 - v0};
}

NamedScene flat(double height_m) { return {hover(height_m), {SceneVariant{}}, {0}}; }

// Z 內的像素改成 0（manual-tests 2.15～2.18）。Z 是 −0.5～0.5 m，外圈到 ±1.25 m（§6）
NamedScene invalid_pixels(std::vector<PixelRect> rects) {
    NamedScene scene = flat(kHoverHeightM);
    scene.variants[0].options.invalid = std::move(rects);
    return scene;
}

PixelRect over_ground(const Config::Camera& camera, double x0, double x1, double y0, double y1) {
    return pixels_over(camera, kHoverHeightM, x0, x1, y0, y1);
}

// 確認的 10 幀（manual-tests 2.19～2.21）：hole_frames 幀有 hole、slope_frames 幀有 slope，其餘是平地。
// 排成循環，同種的幀排在一起；不管從哪一幀開始收，10 幀裡每種的數量都一樣
NamedScene check_frames(std::size_t hole_frames, std::size_t slope_frames) {
    NamedScene scene = flat(kHoverHeightM);
    SceneVariant hole;
    hole.scene.pits.push_back({{-0.25, 0.25, -0.25, 0.25}, kHolePitDepthM});
    SceneVariant slope;
    slope.scene.rise_per_east = std::tan(kSlopeDeg * kPi / 180.0);
    scene.variants.push_back(std::move(hole));
    scene.variants.push_back(std::move(slope));
    scene.cycle.assign(kCheckFrames - hole_frames - slope_frames, 0);
    scene.cycle.insert(scene.cycle.end(), hole_frames, 1);
    scene.cycle.insert(scene.cycle.end(), slope_frames, 2);
    return scene;
}

}  // namespace

const std::vector<std::string>& scene_names() {
    static const std::vector<std::string> names = {
        "flat-3m",          "flat-7.5m",       "zone-2x2-invalid",     "zone-row-invalid", "zone-4-cells-invalid",
        "zone-all-invalid", "check-8ok-2hole", "check-7ok-3hole", "check-4ok-3hole-3slope"};
    return names;
}

std::optional<NamedScene> find_scene(const std::string& name, const Config::Camera& camera) {
    if (name == "flat-3m") {
        return flat(kHoverHeightM);
    }
    if (name == "flat-7.5m") {
        return flat(kHighHoverHeightM);
    }
    if (name == "zone-2x2-invalid") {
        return invalid_pixels({over_ground(camera, 0.0, 0.5, 0.0, 0.5)});
    }
    if (name == "zone-row-invalid") {
        return invalid_pixels({over_ground(camera, 0.0, 0.25, 0.0, 1.5)});
    }
    if (name == "zone-4-cells-invalid") {
        return invalid_pixels({over_ground(camera, -0.5, -0.25, -0.5, -0.25),
                                       over_ground(camera, -0.5, -0.25, 0.25, 0.5),
                                       over_ground(camera, 0.25, 0.5, -0.5, -0.25),
                                       over_ground(camera, 0.25, 0.5, 0.25, 0.5)});
    }
    if (name == "zone-all-invalid") {
        return invalid_pixels({over_ground(camera, -0.5, 0.5, -0.5, 0.5)});
    }
    if (name == "check-8ok-2hole") {
        return check_frames(2, 0);
    }
    if (name == "check-7ok-3hole") {
        return check_frames(3, 0);
    }
    if (name == "check-4ok-3hole-3slope") {
        return check_frames(3, 3);
    }
    return std::nullopt;
}

}  // namespace dev_board::synthetic
