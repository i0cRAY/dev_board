// 展示用：合成深度＋推薦的判斷結果疊圖。只用公開介面（DecisionCore、Config）和 synthetic。
// 每個場景輸出一張 PPM：左邊是降採樣後的深度（越亮越近，紅色是無效像素，黃圈是推薦點），
// 右邊是由上往下看的搜尋位置（上方是機頭，每格 s，顏色是該位置的判斷）。
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "core/config.h"
#include "core/decision_core.h"
#include "synthetic/synthetic_depth.h"

using namespace dev_board;
using synthetic::Block;
using synthetic::Pit;
using synthetic::Pose;
using synthetic::Scene;

namespace {

constexpr double kDegree = 3.14159265358979323846 / 180.0;

struct Rgb {
    std::uint8_t r, g, b;
};

struct Image {
    int w, h;
    std::vector<Rgb> px;
    Image(int width, int height, Rgb fill) : w(width), h(height), px(static_cast<std::size_t>(width * height), fill) {}
    void set(int x, int y, Rgb c) {
        if (x >= 0 && y >= 0 && x < w && y < h) px[static_cast<std::size_t>(y * w + x)] = c;
    }
    void rect(int x0, int y0, int ww, int hh, Rgb c) {
        for (int y = y0; y < y0 + hh; ++y)
            for (int x = x0; x < x0 + ww; ++x) set(x, y, c);
    }
    void ring(int cx, int cy, double r, double thick, Rgb c) {
        for (int y = cy - static_cast<int>(r) - 3; y <= cy + static_cast<int>(r) + 3; ++y)
            for (int x = cx - static_cast<int>(r) - 3; x <= cx + static_cast<int>(r) + 3; ++x) {
                const double d = std::hypot(x - cx, y - cy);
                if (std::abs(d - r) <= thick) set(x, y, c);
            }
    }
    void save(const std::string& path) const {
        std::ofstream out(path, std::ios::binary);
        out << "P6\n" << w << ' ' << h << "\n255\n";
        for (const Rgb& c : px) out.put(static_cast<char>(c.r)).put(static_cast<char>(c.g)).put(static_cast<char>(c.b));
    }
};

Rgb color_of(const std::optional<SuggestReason>& reason) {
    if (!reason) return {46, 160, 67};  // ok
    switch (*reason) {
        case SuggestReason::terrain: return {214, 69, 65};
        case SuggestReason::invalid_depth: return {140, 140, 140};
        case SuggestReason::too_high: return {137, 87, 229};
        case SuggestReason::excluded: return {56, 132, 255};
        case SuggestReason::no_depth:
        case SuggestReason::no_px4:
        case SuggestReason::tilted:
        case SuggestReason::too_low: return {255, 255, 255};
    }
    return {255, 255, 255};
}

Now at(int ms) { return Now{} + std::chrono::milliseconds(ms); }

struct Demo {
    std::string name;
    Scene scene;
    Pose pose;
    synthetic::Options options;
};

Pose hover(double height_m) {
    Pose p;
    p.down_m = -height_m;
    return p;
}

void render(const Config& config, const Demo& demo, const std::string& out_dir) {
    const auto depth = synthetic::synthesize_depth(demo.scene, config.camera, demo.pose, demo.options);
    DecisionCore core(config);
    for (const std::uint32_t t : {450u, 550u}) {
        core.on_attitude({t, demo.pose.roll, demo.pose.pitch, demo.pose.yaw}, at(0));
        core.on_position({t, demo.pose.north_m, demo.pose.east_m, demo.pose.down_m, 0.0, 0.0}, at(0));
    }
    const int dw = config.camera.depth.width;
    const int dh = config.camera.depth.height;
    const Results frame = core.on_depth({1, 500, dw, dh, depth}, at(10));
    const Results res = core.on_suggest_request({1}, at(20));
    const DropSuggestion& s = *res.drop_suggestion;

    // 左：深度
    constexpr int kDepthScale = 4;
    constexpr int kPanel = 480;
    Image img(dw * kDepthScale + 16 + kPanel, std::max(dh * kDepthScale, kPanel), {255, 255, 255});
    std::uint16_t lo = 65535, hi = 0;
    for (std::uint16_t d : depth)
        if (d != 0) lo = std::min(lo, d), hi = std::max(hi, d);
    for (int v = 0; v < dh; ++v)
        for (int u = 0; u < dw; ++u) {
            const std::uint16_t d = depth[static_cast<std::size_t>(v * dw + u)];
            Rgb c{255, 140, 0};
            if (d != 0) {
                const double t = hi > lo ? double(hi - d) / double(hi - lo) : 0.5;
                const auto g = static_cast<std::uint8_t>(40 + 200 * t);
                c = {g, g, g};
            }
            img.rect(u * kDepthScale, v * kDepthScale, kDepthScale, kDepthScale, c);
        }
    // 右：搜尋位置，中心是正下方，上方是機頭（forward），右方是 right
    const double s_m = config.grid.cell_size_m;
    const int range_cells = static_cast<int>(std::ceil(config.suggest.max_distance_m / s_m));
    const int cell_px = kPanel / (2 * range_cells + 1);
    const int ox = dw * kDepthScale + 16 + (kPanel - cell_px * (2 * range_cells + 1)) / 2;
    const int oy = (img.h - cell_px * (2 * range_cells + 1)) / 2;
    img.rect(ox, oy, cell_px * (2 * range_cells + 1), cell_px * (2 * range_cells + 1), {30, 30, 36});
    for (const PlaceCheck& p : s.places) {
        if (std::abs(p.forward_cells) > range_cells || std::abs(p.right_cells) > range_cells) continue;
        const int x = ox + (p.right_cells + range_cells) * cell_px;
        const int y = oy + (range_cells - p.forward_cells) * cell_px;
        img.rect(x, y, cell_px - 1, cell_px - 1, color_of(p.reason));
    }
    // 正下方十字
    const int cx = ox + range_cells * cell_px + cell_px / 2;
    const int cy = oy + range_cells * cell_px + cell_px / 2;
    img.rect(cx - 6, cy - 1, 13, 3, {255, 255, 255});
    img.rect(cx - 1, cy - 6, 3, 13, {255, 255, 255});
    if (s.point) {
        const int fx = static_cast<int>(std::lround(s.point->forward_m / s_m));
        const int rx = static_cast<int>(std::lround(s.point->right_m / s_m));
        img.ring(ox + (rx + range_cells) * cell_px + cell_px / 2, oy + (range_cells - fx) * cell_px + cell_px / 2,
                 cell_px * 2.2, 1.6, {255, 214, 0});
        const double k = double(dw) / config.camera.rgb.width;
        img.ring(static_cast<int>(s.point->pixel_u * k * kDepthScale), static_cast<int>(s.point->pixel_v * k * kDepthScale),
                 14, 2.0, {255, 214, 0});
    }
    img.save(out_dir + "/" + demo.name + ".ppm");

    // 說明文字給 ImageMagick 用
    std::ofstream cap(out_dir + "/" + demo.name + ".txt");
    char buf[256];
    std::string agl = "agl 量不到（null）";
    if (frame.height && frame.height->agl) {
        std::snprintf(buf, sizeof buf, "agl %.2f m", *frame.height->agl);
        agl = buf;
    }
    if (s.ok) {
        std::snprintf(buf, sizeof buf, "｜推薦：前 %.2f m、右 %.2f m", s.point->forward_m, s.point->right_m);
    } else {
        std::snprintf(buf, sizeof buf, "｜找不到：%s", std::string(to_string(*s.reason)).c_str());
    }
    cap << agl << buf;
    std::printf("%-18s %s%s\n", demo.name.c_str(), agl.c_str(), buf);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 3) {
        std::fprintf(stderr, "usage: overlay <config> <out_dir>\n");
        return 2;
    }
    const Config config = load_config(argv[1]);
    std::vector<Demo> demos;

    demos.push_back({"1-flat", {}, hover(7.5), {}});

    Scene pit;
    pit.pits.push_back({{-1.0, 1.0, -1.25, 1.25}, 0.6});
    demos.push_back({"2-pit", pit, hover(7.5), {}});

    Scene rocks;
    for (const auto& c : std::vector<std::pair<double, double>>{{0.0, 0.0}, {1.2, -0.8}, {-0.9, 1.1}, {0.5, 1.6}, {-1.5, -1.2}, {2.0, 0.6}})
        rocks.blocks.push_back({{c.first - 0.25, c.first + 0.25, c.second - 0.25, c.second + 0.25}, 0.5});
    demos.push_back({"3-rocks", rocks, hover(7.5), {}});

    Scene building;
    building.blocks.push_back({{-2.0, 2.0, -6.0, -0.5}, 4.0});
    demos.push_back({"4-building", building, hover(9.0), {}});

    Scene slope;
    slope.rise_per_east = std::tan(15.0 * kDegree);
    demos.push_back({"5-slope-15deg", slope, hover(7.5), {}});

    synthetic::Options invalid;
    invalid.invalid.push_back({60, 40, 40, 40});
    demos.push_back({"6-invalid-pixels", {}, hover(7.5), invalid});

    Pose tilted = hover(7.5);
    tilted.pitch = 3.0 * kDegree;
    tilted.yaw = 30.0 * kDegree;
    synthetic::Options noisy;
    noisy.noise_stddev_m = 0.02;
    noisy.seed = 7;
    demos.push_back({"7-pit-noise-yaw", pit, tilted, noisy});

    for (const Demo& d : demos) render(config, d, argv[2]);
    return 0;
}
