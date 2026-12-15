// 展示用：合成深度餵進 DecisionCore 按一次推薦，每個場景畫兩張 PPM（文字由 compose.sh 加）：
//   map/<場景>.ppm   由上往下看的地圖，機頭朝上：離相機距離的灰階＋可投／不可投半透明＋障礙物外框＋推薦點
//   depth/<場景>.ppm 降採樣後的深度，越近越亮（每張各自拉伸），量不到的像素是橘色，黃圈是推薦點
// 另外輸出圖例用的色塊 legend/*.ppm，跟地圖用同一套畫法，顏色才會一致。
// 只用公開介面（DecisionCore、Config）和 synthetic；地面高度直接用場景的幾何算，不做相機投影。
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <optional>
#include <string>
#include <vector>

#include "core/config.h"
#include "core/decision_core.h"
#include "synthetic/synthetic_depth.h"

using namespace dev_board;
using synthetic::Block;
using synthetic::Footprint;
using synthetic::Pit;
using synthetic::Pose;
using synthetic::Scene;

namespace {

constexpr double kDegree = 3.14159265358979323846 / 180.0;
constexpr int kHeightPx = 720;  // 兩張圖的高度，投影片並排時一樣高
constexpr int kDepthScale = kHeightPx / 120;
constexpr int kMarginCells = 2;  // 裁切時看得到的範圍外再留幾格

struct Rgb {
    std::uint8_t r, g, b;
};

constexpr Rgb kWhite{255, 255, 255};
constexpr Rgb kBlack{20, 20, 20};
constexpr Rgb kYellow{255, 214, 0};
constexpr Rgb kOrange{255, 140, 0};
constexpr Rgb kGreen{30, 170, 70};
constexpr Rgb kRed{220, 50, 50};

struct Image {
    int w, h;
    std::vector<Rgb> px;
    Image(int width, int height, Rgb fill) : w(width), h(height), px(static_cast<std::size_t>(width * height), fill) {}
    Rgb get(int x, int y) const { return px[static_cast<std::size_t>(y * w + x)]; }
    void set(int x, int y, Rgb c) {
        if (x >= 0 && y >= 0 && x < w && y < h) px[static_cast<std::size_t>(y * w + x)] = c;
    }
    void rect(int x0, int y0, int ww, int hh, Rgb c) {
        for (int y = y0; y < y0 + hh; ++y)
            for (int x = x0; x < x0 + ww; ++x) set(x, y, c);
    }
    void ring(double cx, double cy, double r, double thick, Rgb c) {
        for (int y = static_cast<int>(cy - r - thick) - 1; y <= static_cast<int>(cy + r + thick) + 1; ++y)
            for (int x = static_cast<int>(cx - r - thick) - 1; x <= static_cast<int>(cx + r + thick) + 1; ++x)
                if (std::abs(std::hypot(x + 0.5 - cx, y + 0.5 - cy) - r) <= thick) set(x, y, c);
    }
    void save(const std::string& path) const {
        std::ofstream out(path, std::ios::binary);
        out << "P6\n" << w << ' ' << h << "\n255\n";
        for (const Rgb& c : px) out.put(static_cast<char>(c.r)).put(static_cast<char>(c.g)).put(static_cast<char>(c.b));
    }
};

Rgb gray(int g) {
    const auto v = static_cast<std::uint8_t>(std::clamp(g, 0, 255));
    return {v, v, v};
}

Rgb mix(Rgb a, Rgb b, double t) {
    auto f = [t](int x, int y) { return static_cast<std::uint8_t>(std::lround(x * (1 - t) + y * t)); };
    return {f(a.r, b.r), f(a.g, b.g), f(a.b, b.b)};
}

constexpr int kNearGray = 240, kFarGray = 40;

// 離相機的距離 → 灰階，越近越亮。深度圖和地圖用同一個範圍（該場景深度幀裡最近～最遠），
// 同一塊地面在兩張圖上一樣亮
struct Shade {
    double near_m, far_m;
    int operator()(double z_m) const {
        const double t = far_m > near_m ? std::clamp((far_m - z_m) / (far_m - near_m), 0.0, 1.0) : 0.5;
        return static_cast<int>(std::lround(kFarGray + (kNearGray - kFarGray) * t));
    }
};

Shade shade_of(const std::vector<std::uint16_t>& depth_mm) {
    std::uint16_t lo = 65535, hi = 0;
    for (std::uint16_t d : depth_mm)
        if (d != 0) lo = std::min(lo, d), hi = std::max(hi, d);
    return {lo / 1000.0, hi / 1000.0};
}

// 疊色前先把底圖壓到窄的亮度範圍，屋頂這種亮的地方疊出來的綠／紅才會跟圖例一樣深，
// 又留一點起伏讓斜坡看得出來
Rgb tint(int ground, Rgb color) {
    return mix(gray(90 + (ground - kFarGray) * 25 / (kNearGray - kFarGray)), color, 0.55);
}

// 格線：搜尋位置之間用深一點的同色細線隔開，看得出是一格一格判斷的
Rgb grid_line(Rgb c) { return mix(c, kBlack, 0.45); }

// 斜線：深度量不到的位置
bool hatch(int x, int y) { return ((x - y) % 14 + 14) % 14 < 3; }

void mark_point(Image& img, double x, double y) {
    img.ring(x, y, 26, 6.0, kBlack);
    img.ring(x, y, 26, 3.5, kYellow);
    img.rect(static_cast<int>(x) - 5, static_cast<int>(y) - 5, 11, 11, kYellow);
}

// 左上角的機頭箭頭（文字「機頭」由 compose.sh 加在右邊）
void nose_arrow(Image& img) {
    constexpr int kX = 34, kTop = 18, kHalf = 16, kHead = 30, kShaft = 30;
    for (int pass = 0; pass < 2; ++pass) {
        const int grow = pass == 0 ? 3 : 0;
        const Rgb c = pass == 0 ? kBlack : kWhite;
        for (int y = 0; y <= kHead + grow; ++y) {
            const int half = (y * (kHalf + grow)) / (kHead + grow);
            img.rect(kX - half, kTop - grow + y, 2 * half + 1, 1, c);
        }
        img.rect(kX - 5 - grow, kTop + kHead, 11 + 2 * grow, kShaft + grow, c);
    }
}

Now at(int ms) { return Now{} + std::chrono::milliseconds(ms); }

struct Demo {
    std::string name;
    Scene scene;
    Pose pose;
    synthetic::Options options;
};

struct Run {
    const Demo* demo;
    std::vector<std::uint16_t> depth;
    std::optional<double> agl_m;
    DropSuggestion suggestion;
};

Run run(const Config& config, const Demo& demo) {
    Run r{&demo, synthetic::synthesize_depth(demo.scene, config.camera, demo.pose, demo.options), {}, {}};
    DecisionCore core(config);
    for (const std::uint32_t t : {450u, 550u}) {
        core.on_attitude({t, demo.pose.roll, demo.pose.pitch, demo.pose.yaw}, at(0));
        core.on_position({t, demo.pose.north_m, demo.pose.east_m, demo.pose.down_m, 0.0, 0.0}, at(0));
    }
    const Results frame =
        core.on_depth({1, 500, config.camera.depth.width, config.camera.depth.height, r.depth}, at(10));
    if (frame.height) r.agl_m = frame.height->agl;
    r.suggestion = *core.on_suggest_request({1}, at(20)).drop_suggestion;
    return r;
}

// 地圖的像素 ↔ 機身水平座標（forward 往機頭、right 往右，公尺）；中心是機身正下方
struct MapFrame {
    double cell_m;
    int forward_cells, right_cells;  // 裁切範圍：±幾格
    double px_per_m;
    int w, h;
    MapFrame(double s, int f, int r)
        : cell_m(s), forward_cells(f), right_cells(r), px_per_m(kHeightPx / ((2 * f + 1) * s)),
          w(static_cast<int>(std::lround((2 * r + 1) * s * px_per_m))), h(kHeightPx) {}
    double forward_m(int y) const { return (h / 2.0 - (y + 0.5)) / px_per_m; }
    double right_m(int x) const { return ((x + 0.5) - w / 2.0) / px_per_m; }
    double x_of(double right) const { return w / 2.0 + right * px_per_m; }
    double y_of(double forward) const { return h / 2.0 - forward * px_per_m; }
};

bool inside(const Footprint& f, double n, double e) {
    return n >= f.north_min_m && n <= f.north_max_m && e >= f.east_min_m && e <= f.east_max_m;
}

// 機身水平座標 → 世界 NED 的 north、east（只轉 yaw，地圖是水平的）
void to_world(const Pose& pose, double fwd, double rgt, double& n, double& e) {
    n = pose.north_m + fwd * std::cos(pose.yaw) - rgt * std::sin(pose.yaw);
    e = pose.east_m + fwd * std::sin(pose.yaw) + rgt * std::cos(pose.yaw);
}

// 跟 synthetic 一樣：坑和凸起都是相對傾斜地面的高度，凸起蓋過坑
double ground_up_m(const Scene& sc, double n, double e) {
    double rel = 0.0;
    for (const Pit& p : sc.pits)
        if (inside(p.footprint, n, e)) rel = -p.depth_m;
    for (const Block& b : sc.blocks)
        if (inside(b.footprint, n, e)) rel = b.height_m;
    return sc.rise_per_north * n + sc.rise_per_east * e + rel;
}

// 跟深度幀一樣的 z 距離：地面點到相機、投影在光軸上（光軸是機身 +z，§5；t_cam 是 0）。
// 機身有俯仰時，平地在深度圖上也有漸層，地圖照樣畫才對得起來
double camera_z_m(const Pose& pose, double n, double e, double down) {
    const double cr = std::cos(pose.roll), sr = std::sin(pose.roll);
    const double cp = std::cos(pose.pitch), sp = std::sin(pose.pitch);
    const double cy = std::cos(pose.yaw), sy = std::sin(pose.yaw);
    // 機身 → NED 旋轉矩陣（ZYX）的第三欄，也就是機身 +z 在 NED 的方向
    const double an = cy * sp * cr + sy * sr, ae = sy * sp * cr - cy * sr, ad = cp * cr;
    return (n - pose.north_m) * an + (e - pose.east_m) * ae + (down - pose.down_m) * ad;
}

std::vector<int> terrain_gray(const MapFrame& f, const Demo& demo, const Shade& shade) {
    std::vector<int> g(static_cast<std::size_t>(f.w * f.h));
    for (int y = 0; y < f.h; ++y)
        for (int x = 0; x < f.w; ++x) {
            double n, e;
            to_world(demo.pose, f.forward_m(y), f.right_m(x), n, e);
            g[static_cast<std::size_t>(y * f.w + x)] = shade(camera_z_m(demo.pose, n, e, -ground_up_m(demo.scene, n, e)));
        }
    return g;
}

// 每個像素落在哪個搜尋位置；nullptr 是沒有判斷（看不到）
std::vector<const PlaceCheck*> place_lookup(const MapFrame& f, const DropSuggestion& s) {
    const int fw = 2 * f.forward_cells + 1, rw = 2 * f.right_cells + 1;
    std::vector<const PlaceCheck*> grid(static_cast<std::size_t>(fw * rw), nullptr);
    for (const PlaceCheck& p : s.places)
        if (std::abs(p.forward_cells) <= f.forward_cells && std::abs(p.right_cells) <= f.right_cells)
            grid[static_cast<std::size_t>((p.forward_cells + f.forward_cells) * rw + p.right_cells + f.right_cells)] = &p;
    std::vector<const PlaceCheck*> out(static_cast<std::size_t>(f.w * f.h), nullptr);
    for (int y = 0; y < f.h; ++y)
        for (int x = 0; x < f.w; ++x) {
            const long fc = std::lround(f.forward_m(y) / f.cell_m);
            const long rc = std::lround(f.right_m(x) / f.cell_m);
            if (std::abs(fc) > f.forward_cells || std::abs(rc) > f.right_cells) continue;
            out[static_cast<std::size_t>(y * f.w + x)] =
                grid[static_cast<std::size_t>((fc + f.forward_cells) * rw + rc + f.right_cells)];
        }
    return out;
}

// 障礙物外框：凸起實線、坑虛線，畫在 footprint 內側
void outline(Image& img, const MapFrame& f, const Pose& pose, const Footprint& fp, bool dashed) {
    std::vector<char> in(static_cast<std::size_t>(f.w * f.h));
    for (int y = 0; y < f.h; ++y)
        for (int x = 0; x < f.w; ++x) {
            double n, e;
            to_world(pose, f.forward_m(y), f.right_m(x), n, e);
            in[static_cast<std::size_t>(y * f.w + x)] = inside(fp, n, e);
        }
    constexpr int kThick = 3;
    auto at_in = [&](int x, int y) {
        return x >= 0 && y >= 0 && x < f.w && y < f.h && in[static_cast<std::size_t>(y * f.w + x)];
    };
    for (int y = 0; y < f.h; ++y)
        for (int x = 0; x < f.w; ++x) {
            // 棋盤式切虛線，任何方向的邊都會斷開
            if (!at_in(x, y) || (dashed && (x / 12 + y / 12) % 2)) continue;
            bool edge = false;
            for (int dy = -kThick; dy <= kThick && !edge; ++dy)
                for (int dx = -kThick; dx <= kThick && !edge; ++dx) edge = !at_in(x + dx, y + dy);
            if (edge) img.set(x, y, kWhite);
        }
}

void scale_bar(Image& img, const MapFrame& f) {
    constexpr double kBarM = 2.0;
    const int len = static_cast<int>(std::lround(kBarM * f.px_per_m));
    img.rect(22, f.h - 34, len + 4, 14, kBlack);
    img.rect(24, f.h - 32, len, 10, kWhite);
}

Image render_map(const MapFrame& f, const Run& r) {
    Image img(f.w, f.h, kWhite);
    const std::vector<int> ground = terrain_gray(f, *r.demo, shade_of(r.depth));
    const std::vector<const PlaceCheck*> place = place_lookup(f, r.suggestion);
    for (int y = 0; y < f.h; ++y)
        for (int x = 0; x < f.w; ++x) {
            const std::size_t i = static_cast<std::size_t>(y * f.w + x);
            const PlaceCheck* p = place[i];
            if (!p) {
                img.set(x, y, gray(ground[i]));
                continue;
            }
            Rgb c = tint(ground[i], p->reason ? kRed : kGreen);
            if (p->reason == SuggestReason::invalid_depth && hatch(x, y)) c = mix(c, kWhite, 0.8);
            // 格子的右緣和下緣：下一個像素已經是別的搜尋位置
            const bool edge = (x + 1 < f.w && place[i + 1] != p) || (y + 1 < f.h && place[i + static_cast<std::size_t>(f.w)] != p);
            if (edge) c = grid_line(c);
            img.set(x, y, c);
        }
    for (const Block& b : r.demo->scene.blocks) outline(img, f, r.demo->pose, b.footprint, false);
    for (const Pit& p : r.demo->scene.pits) outline(img, f, r.demo->pose, p.footprint, true);
    if (r.suggestion.point) mark_point(img, f.x_of(r.suggestion.point->right_m), f.y_of(r.suggestion.point->forward_m));
    nose_arrow(img);
    scale_bar(img, f);
    return img;
}

Image render_depth(const Config& config, const Run& r) {
    const int dw = config.camera.depth.width;
    const int dh = config.camera.depth.height;
    Image img(dw * kDepthScale, dh * kDepthScale, kWhite);
    const Shade shade = shade_of(r.depth);
    for (int v = 0; v < dh; ++v)
        for (int u = 0; u < dw; ++u) {
            const std::uint16_t d = r.depth[static_cast<std::size_t>(v * dw + u)];
            const Rgb c = d == 0 ? kOrange : gray(shade(d / 1000.0));
            img.rect(u * kDepthScale, v * kDepthScale, kDepthScale, kDepthScale, c);
        }
    if (r.suggestion.point) {
        // pixel_u/v 是 RGB 畫面的像素，換到降採樣後的深度再放大
        const double k = double(dw) / config.camera.rgb.width * kDepthScale;
        mark_point(img, (r.suggestion.point->pixel_u + 0.5) * k, (r.suggestion.point->pixel_v + 0.5) * k);
    }
    nose_arrow(img);
    return img;
}

// 7 張地圖用同一個裁切範圍：所有場景有判斷的位置再往外留 kMarginCells
MapFrame common_frame(const Config& config, const std::vector<Run>& runs) {
    const double s = config.grid.cell_size_m;
    const int limit = static_cast<int>(std::ceil(config.suggest.max_distance_m / s));
    int f = 0, r = 0;
    for (const Run& one : runs)
        for (const PlaceCheck& p : one.suggestion.places) {
            f = std::max(f, std::abs(p.forward_cells));
            r = std::max(r, std::abs(p.right_cells));
        }
    return MapFrame(s, std::min(f + kMarginCells, limit), std::min(r + kMarginCells, limit));
}

void save_legend(const std::string& dir) {
    constexpr int kSwatch = 48;
    const int ground = (kNearGray + kFarGray) / 2;
    // 色塊畫成 3×3 格，跟地圖一樣有格線
    constexpr int kCell = kSwatch / 3;
    auto cells = [&](Rgb fill, bool hatched, const std::string& name) {
        Image img(kSwatch, kSwatch, fill);
        for (int y = 0; y < kSwatch; ++y)
            for (int x = 0; x < kSwatch; ++x) {
                Rgb c = fill;
                if (hatched && hatch(x, y)) c = mix(c, kWhite, 0.8);
                if (x % kCell == kCell - 1 || y % kCell == kCell - 1) c = grid_line(c);
                img.set(x, y, c);
            }
        img.save(dir + "/" + name + ".ppm");
    };
    cells(tint(ground, kGreen), false, "ok");
    cells(tint(ground, kRed), false, "bad");
    cells(tint(ground, kRed), true, "invalid");
    for (const bool dashed : {false, true}) {
        Image box(kSwatch, kSwatch, gray(ground));
        for (int y = 2; y < kSwatch - 2; ++y)
            for (int x = 2; x < kSwatch - 2; ++x) {
                const bool edge = x < 6 || y < 6 || x >= kSwatch - 6 || y >= kSwatch - 6;
                if (edge && !(dashed && (x / 8 + y / 8) % 2)) box.set(x, y, kWhite);
            }
        box.save(dir + (dashed ? "/pit.ppm" : "/block.ppm"));
    }
    Image point(64, 64, kWhite);
    mark_point(point, 32, 32);
    point.save(dir + "/point.ppm");
    Image depth(240, kSwatch, kWhite);
    for (int x = 0; x < 240; ++x)
        depth.rect(x, 0, 1, kSwatch, gray(static_cast<int>(std::lround(kFarGray + (kNearGray - kFarGray) * x / 239.0))));
    depth.save(dir + "/depth.ppm");
    Image orange(kSwatch, kSwatch, kOrange);
    orange.save(dir + "/no_depth.ppm");
}

// 給 README 抄的結果，例如「agl 8.10 m；推薦往後 2.75 m」
void print_result(const Run& r) {
    char agl[64] = "agl 量不到";
    if (r.agl_m) std::snprintf(agl, sizeof agl, "agl %.2f m", *r.agl_m);
    std::string result;
    const DropSuggestion& s = r.suggestion;
    if (!s.ok) {
        result = "找不到：" + std::string(to_string(*s.reason));
    } else {
        char buf[96];
        const double f = s.point->forward_m, rt = s.point->right_m;
        if (f == 0.0 && rt == 0.0) {
            result = "推薦正下方";
        } else {
            result = "推薦";
            if (f != 0.0) std::snprintf(buf, sizeof buf, "往%s %.2f m", f > 0 ? "前" : "後", std::abs(f)), result += buf;
            if (f != 0.0 && rt != 0.0) result += "、";
            if (rt != 0.0) std::snprintf(buf, sizeof buf, "往%s %.2f m", rt > 0 ? "右" : "左", std::abs(rt)), result += buf;
        }
    }
    std::printf("%-18s %s；%s\n", r.demo->name.c_str(), agl, result.c_str());
}

Pose hover(double height_m) {
    Pose p;
    p.down_m = -height_m;
    return p;
}

std::vector<Demo> demos() {
    std::vector<Demo> d;
    d.push_back({"1-flat", {}, hover(7.5), {}});

    Scene pit;
    pit.pits.push_back({{-1.0, 1.0, -1.25, 1.25}, 0.6});
    d.push_back({"2-pit", pit, hover(7.5), {}});

    Scene rocks;
    for (const auto& c : std::vector<std::pair<double, double>>{{0.0, 0.0}, {1.2, -0.8}, {-0.9, 1.1}, {0.5, 1.6}, {-1.5, -1.2}, {2.0, 0.6}})
        rocks.blocks.push_back({{c.first - 0.25, c.first + 0.25, c.second - 0.25, c.second + 0.25}, 0.5});
    d.push_back({"3-rocks", rocks, hover(7.5), {}});

    Scene building;
    building.blocks.push_back({{-2.0, 2.0, -6.0, -0.5}, 4.0});
    d.push_back({"4-building", building, hover(9.0), {}});

    Scene slope;
    slope.rise_per_east = std::tan(15.0 * kDegree);
    d.push_back({"5-slope-15deg", slope, hover(7.5), {}});

    synthetic::Options invalid;
    invalid.invalid.push_back({60, 40, 40, 40});
    d.push_back({"6-invalid-pixels", {}, hover(7.5), invalid});

    Pose tilted = hover(7.5);
    tilted.pitch = 3.0 * kDegree;
    tilted.yaw = 30.0 * kDegree;
    synthetic::Options noisy;
    noisy.noise_stddev_m = 0.02;
    noisy.seed = 7;
    d.push_back({"7-pit-noise-yaw", pit, tilted, noisy});
    return d;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 3) {
        std::fprintf(stderr, "usage: overlay <config> <out_dir>（out_dir 底下要先有 map/ depth/ legend/）\n");
        return 2;
    }
    const Config config = load_config(argv[1]);
    const std::string out = argv[2];
    const std::vector<Demo> list = demos();
    std::vector<Run> runs;
    for (const Demo& d : list) runs.push_back(run(config, d));
    const MapFrame frame = common_frame(config, runs);
    for (const Run& r : runs) {
        render_map(frame, r).save(out + "/map/" + r.demo->name + ".ppm");
        render_depth(config, r).save(out + "/depth/" + r.demo->name + ".ppm");
        print_result(r);
    }
    save_legend(out + "/legend");
    std::printf("map %dx%d（±%d×±%d 格），depth %dx%d\n", frame.w, frame.h, frame.forward_cells, frame.right_cells,
                config.camera.depth.width * kDepthScale, config.camera.depth.height * kDepthScale);
    return 0;
}
