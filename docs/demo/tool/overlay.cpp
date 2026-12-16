// 展示用：合成深度餵進 DecisionCore 按一次推薦，每個場景畫兩張 PPM（文字由 compose.sh 加）：
//   map/<場景>.ppm   由上往下看的地圖，機頭朝上，範圍剛好框住深度點：離相機距離的灰階＋可投／不可投半透明＋
//                    推薦點；沒有深度點的地方（畫面外、被擋住、量不到）畫淡灰斜線
//   depth/<場景>.ppm 降採樣後的深度，越近越亮（每張各自拉伸），量不到的像素是橘色，黃點是推薦點
// 另外輸出圖例用的色塊 legend/*.ppm，跟地圖用同一套畫法，顏色才會一致。
// 只用公開介面（DecisionCore、Config）和 synthetic。地圖只畫開發板拿得到的資訊（深度幀、姿態、核心的輸出），
// 不用場景的幾何：要模擬連 Gazebo 時，開發板只收得到深度。場景只用來產生合成深度。
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "core/config.h"
#include "core/decision_core.h"
#include "synthetic/synthetic_depth.h"

using namespace dev_board;
using synthetic::Pose;
using synthetic::Scene;

namespace {

constexpr double kDegree = 3.14159265358979323846 / 180.0;
constexpr int kDepthScale = 6;  // 深度圖 160×120 放大成 960×720，地圖也畫成同樣大小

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
    void dot(double cx, double cy, double r, Rgb c) {
        for (int y = static_cast<int>(cy - r) - 1; y <= static_cast<int>(cy + r) + 1; ++y)
            for (int x = static_cast<int>(cx - r) - 1; x <= static_cast<int>(cx + r) + 1; ++x)
                if (std::hypot(x + 0.5 - cx, y + 0.5 - cy) <= r) set(x, y, c);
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

// 沒拍到（沒有深度點）的地方：白底上淡灰色的細斜線，方向跟 hatch 相反，
// 不會跟「深度量不到」的紅底斜線搞混，也跟很亮的屋頂分得開
constexpr Rgb kUnseenLine{190, 190, 190};
bool unseen_hatch(int x, int y) { return (x + y) % 10 < 2; }

// 推薦點：只標位置的小黃點，大小沒有意義（範圍由 zone_boxes 的黃框表示）
void mark_point(Image& img, double x, double y) {
    img.dot(x, y, 7.0, kBlack);
    img.dot(x, y, 5.0, kYellow);
}

// 推薦點的判斷範圍：以推薦點為中心、半邊長 half_m 的正方形（機身水平座標），to_px 把 (forward, right) 換成像素。
// 沿著四邊每 0.01 m 取一點蓋圓點，深度圖上傾斜時是四邊形也畫得出來。先畫黑邊再畫黃色，深淺底圖上都看得到
template <class ToPx>
void zone_box(Image& img, const DropPoint& p, double half_m, double thick, ToPx to_px) {
    constexpr double kStep = 0.01;
    const int n = static_cast<int>(std::lround(2 * half_m / kStep));
    for (int pass = 0; pass < 2; ++pass)
        for (int side = 0; side < 4; ++side)
            for (int i = 0; i <= n; ++i) {
                const double t = -half_m + i * kStep;
                const double f = side < 2 ? (side == 0 ? half_m : -half_m) : t;
                const double r = side < 2 ? t : (side == 2 ? half_m : -half_m);
                const std::array<double, 2> xy = to_px(p.forward_m + f, p.right_m + r);
                img.dot(xy[0], xy[1], pass == 0 ? thick + 1.5 : thick, pass == 0 ? kBlack : kYellow);
            }
}

// Z（內框）和 Z＋外圈（外框）：evaluate 判斷這個推薦點時看的地面（§6.2）
template <class ToPx>
void zone_boxes(Image& img, const Config& config, const DropPoint& p, ToPx to_px) {
    const double half_zone_m = config.zone.width_m / 2;
    zone_box(img, p, half_zone_m + config.zone.ring_width_m, 2.5, to_px);
    zone_box(img, p, half_zone_m, 1.2, to_px);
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

// 地圖的像素 ↔ 機身水平座標（forward 往機頭、right 往右，公尺；原點是機身正下方）。
// 範圍是深度點的外接矩形，放大到跟深度圖一樣的像素大小，兩軸同比例
struct MapFrame {
    double cell_m;
    double forward0_m, right0_m;  // 地圖中心
    double px_per_m;
    int w, h;
    double forward_m(int y) const { return forward0_m + (h / 2.0 - (y + 0.5)) / px_per_m; }
    double right_m(int x) const { return right0_m + ((x + 0.5) - w / 2.0) / px_per_m; }
    double x_of(double right) const { return w / 2.0 + (right - right0_m) * px_per_m; }
    double y_of(double forward) const { return h / 2.0 - (forward - forward0_m) * px_per_m; }
};

// 機身水平座標 → 世界 NED 的 north、east（只轉 yaw，地圖是水平的）
void to_world(const Pose& pose, double fwd, double rgt, double& n, double& e) {
    n = pose.north_m + fwd * std::cos(pose.yaw) - rgt * std::sin(pose.yaw);
    e = pose.east_m + fwd * std::sin(pose.yaw) + rgt * std::cos(pose.yaw);
}

using Vec3 = std::array<double, 3>;

// 世界 NED 的向量 → 機身 FRD：synthetic 用的 Rz(yaw)·Ry(pitch)·Rx(roll) 倒過來做
Vec3 to_body(const Pose& pose, const Vec3& ned) {
    const double cr = std::cos(pose.roll), sr = std::sin(pose.roll);
    const double cp = std::cos(pose.pitch), sp = std::sin(pose.pitch);
    const double cy = std::cos(pose.yaw), sy = std::sin(pose.yaw);
    const double f = cy * ned[0] + sy * ned[1], y = -sy * ned[0] + cy * ned[1];
    const double x = cp * f - sp * ned[2], z1 = sp * f + cp * ned[2];
    return {x, cr * y + sr * z1, -sr * y + cr * z1};
}

// 機身 FRD → 世界 NED
Vec3 to_ned(const Pose& pose, const Vec3& b) {
    const double cr = std::cos(pose.roll), sr = std::sin(pose.roll);
    const double cp = std::cos(pose.pitch), sp = std::sin(pose.pitch);
    const double cy = std::cos(pose.yaw), sy = std::sin(pose.yaw);
    const double y = cr * b[1] - sr * b[2], z = sr * b[1] + cr * b[2];
    const double f = cp * b[0] + sp * z, down = cp * z - sp * b[0];
    return {cy * f - sy * y, sy * f + cy * y, down};
}

// 地面點在相機裡的位置：z 是跟深度幀一樣的 z 距離（光軸是機身 +z，t_cam 是 0），
// u、v 是降採樣後深度圖的像素。相機光學座標 (x, y, 1) ↔ 機身 (−y, x, 1)（§5）
struct CameraPoint {
    double z_m, u, v;
};

CameraPoint project(const Pose& pose, const Intrinsics& k, double n, double e, double down) {
    const Vec3 b = to_body(pose, {n - pose.north_m, e - pose.east_m, down - pose.down_m});
    return {b[2], k.cx + k.fx * b[1] / b[2], k.cy - k.fy * b[0] / b[2]};
}

// 深度圖上的一點 (u, v)、z 距離 → 機身水平座標 (forward, right) 和往上的高度（相對相機，公尺）
struct HorizontalPoint {
    double forward_m, right_m, up_m;
    double z_m;  // 反投影用的 z 距離
};

HorizontalPoint unproject(const Pose& pose, const Intrinsics& k, double u, double v, double z_m) {
    const double x = (u - k.cx) / k.fx, y = (v - k.cy) / k.fy;
    const Vec3 d = to_ned(pose, {-y * z_m, x * z_m, z_m});
    return {std::cos(pose.yaw) * d[0] + std::sin(pose.yaw) * d[1], -std::sin(pose.yaw) * d[0] + std::cos(pose.yaw) * d[1], -d[2],
            z_m};
}

// 每個深度像素在地面上佔的四邊形：四個角各取共用這個角、而且跟自己深度接近（差 < kJoinM）的像素的平均深度，
// 連續的地面才會接成一片；深度差很多（屋頂邊、坑壁擋住坑底）就不接，中間沒拍到的地方留白
struct DepthMesh {
    static constexpr double kJoinM = 0.3;  // 比 7-pit 的 2 cm 雜訊和斜坡相鄰像素的差大很多，比最矮的障礙物 0.5 m 小
    const Intrinsics& k;
    const Pose& pose;
    const std::vector<std::uint16_t>& depth_mm;
    double z_m(int u, int v) const {
        if (u < 0 || v < 0 || u >= k.width || v >= k.height) return 0.0;
        return depth_mm[static_cast<std::size_t>(v * k.width + u)] / 1000.0;
    }
    // 像素 (u, v) 的角 (u + du, v + dv)，du、dv 是 0 或 1
    HorizontalPoint corner(int u, int v, int du, int dv) const {
        const double own = z_m(u, v);
        double sum = 0.0;
        int n = 0;
        for (int a = du - 1; a <= du; ++a)
            for (int b = dv - 1; b <= dv; ++b) {
                const double z = z_m(u + a, v + b);
                if (z > 0.0 && std::abs(z - own) < kJoinM) sum += z, ++n;
            }
        return unproject(pose, k, u + du, v + dv, sum / n);  // 自己一定算進去，n ≥ 1
    }
};

MapFrame view_frame(const Config& config, const Run& r) {
    const Intrinsics& k = config.camera.depth;
    const DepthMesh mesh{k, r.demo->pose, r.depth};
    double f_lo = 1e9, f_hi = -1e9, r_lo = 1e9, r_hi = -1e9;
    for (int v = 0; v < k.height; ++v)
        for (int u = 0; u < k.width; ++u) {
            if (mesh.z_m(u, v) <= 0.0) continue;
            for (int c = 0; c < 4; ++c) {
                const HorizontalPoint p = mesh.corner(u, v, c % 2, c / 2);
                f_lo = std::min(f_lo, p.forward_m), f_hi = std::max(f_hi, p.forward_m);
                r_lo = std::min(r_lo, p.right_m), r_hi = std::max(r_hi, p.right_m);
            }
        }
    const int w = k.width * kDepthScale, h = k.height * kDepthScale;
    const double ppm = std::min(w / (r_hi - r_lo), h / (f_hi - f_lo));
    return {config.grid.cell_size_m, (f_lo + f_hi) / 2, (r_lo + r_hi) / 2, ppm, w, h};
}

// 每個地圖像素的灰階：把每個深度像素的四邊形（拆成兩個三角形）畫到地圖上，同一個位置取最高的，
// 跟由上往下看一樣。沒有深度點蓋到的是 nullopt（留白）
std::vector<std::optional<int>> terrain_gray(const MapFrame& f, const Intrinsics& k, const Run& r, const Shade& shade) {
    const std::size_t n = static_cast<std::size_t>(f.w * f.h);
    std::vector<std::optional<int>> g(n);
    std::vector<double> top(n, -1e9);
    const DepthMesh mesh{k, r.demo->pose, r.depth};
    struct Vertex {
        double x, y, up_m, z_m;
    };
    auto fill = [&](const Vertex& a, const Vertex& b, const Vertex& c) {
        const double area = (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);
        if (area == 0.0) return;
        const int x0 = std::max(0, static_cast<int>(std::floor(std::min({a.x, b.x, c.x}))));
        const int x1 = std::min(f.w - 1, static_cast<int>(std::ceil(std::max({a.x, b.x, c.x}))));
        const int y0 = std::max(0, static_cast<int>(std::floor(std::min({a.y, b.y, c.y}))));
        const int y1 = std::min(f.h - 1, static_cast<int>(std::ceil(std::max({a.y, b.y, c.y}))));
        for (int y = y0; y <= y1; ++y)
            for (int x = x0; x <= x1; ++x) {
                const double px = x + 0.5, py = y + 0.5;
                const double wa = ((b.x - px) * (c.y - py) - (c.x - px) * (b.y - py)) / area;
                const double wb = ((c.x - px) * (a.y - py) - (a.x - px) * (c.y - py)) / area;
                const double wc = 1.0 - wa - wb;
                if (wa < 0.0 || wb < 0.0 || wc < 0.0) continue;
                const double up = wa * a.up_m + wb * b.up_m + wc * c.up_m;
                const std::size_t i = static_cast<std::size_t>(y * f.w + x);
                if (up <= top[i]) continue;
                top[i] = up;
                g[i] = shade(wa * a.z_m + wb * b.z_m + wc * c.z_m);
            }
    };
    for (int v = 0; v < k.height; ++v)
        for (int u = 0; u < k.width; ++u) {
            if (mesh.z_m(u, v) <= 0.0) continue;
            std::array<Vertex, 4> q;
            for (int c = 0; c < 4; ++c) {
                const int du = c % 2, dv = c / 2;
                const HorizontalPoint p = mesh.corner(u, v, du, dv);
                q[static_cast<std::size_t>(c)] = {f.x_of(p.right_m), f.y_of(p.forward_m), p.up_m, p.z_m};
            }
            fill(q[0], q[1], q[3]);
            fill(q[0], q[3], q[2]);
        }
    return g;
}
// 每個像素落在哪個搜尋位置；只收 places[0, shown)，nullptr 是沒有判斷（或還沒判到）
std::vector<const PlaceCheck*> place_lookup(const MapFrame& f, const DropSuggestion& s, std::size_t shown) {
    std::map<std::pair<long, long>, const PlaceCheck*> by_cell;
    for (std::size_t i = 0; i < std::min(shown, s.places.size()); ++i)
        by_cell[{s.places[i].forward_cells, s.places[i].right_cells}] = &s.places[i];
    std::vector<const PlaceCheck*> out(static_cast<std::size_t>(f.w * f.h), nullptr);
    for (int y = 0; y < f.h; ++y)
        for (int x = 0; x < f.w; ++x) {
            const auto it = by_cell.find({std::lround(f.forward_m(y) / f.cell_m), std::lround(f.right_m(x) / f.cell_m)});
            if (it != by_cell.end()) out[static_cast<std::size_t>(y * f.w + x)] = it->second;
        }
    return out;
}

// 判斷地圖要畫哪些東西。預設值 = 完整的判斷地圖（map/、combined/ 用的）
struct MapView {
    std::size_t shown = SIZE_MAX;    // places[0, shown) 塗色，其他照「沒有判斷」畫灰
    std::vector<char> dimmed;        // 依 places 的索引；非 0 的格子變淡。空的 = 都不淡
    std::optional<std::size_t> box;  // 在 places[*box] 畫黃色內外框
    bool show_point = true;          // 推薦點的黃點和它的內外框
};

// 搜尋位置的 Z 中心（機身水平座標），只填 forward_m、right_m，給 zone_boxes 用
DropPoint center_of(const PlaceCheck& p, double cell_m) {
    return {0, 0, p.forward_cells * cell_m, p.right_cells * cell_m, 0.0, 0.0, 0.0, 0.0, std::nullopt};
}

Image render_map(const Config& config, const Run& r, const MapView& view = {}) {
    const MapFrame f = view_frame(config, r);
    Image img(f.w, f.h, kWhite);
    const std::vector<std::optional<int>> ground = terrain_gray(f, config.camera.depth, r, shade_of(r.depth));
    const std::vector<const PlaceCheck*> place = place_lookup(f, r.suggestion, view.shown);
    const auto dimmed = [&](const PlaceCheck* p) {
        const auto i = static_cast<std::size_t>(p - r.suggestion.places.data());
        return i < view.dimmed.size() && view.dimmed[i];
    };
    for (int y = 0; y < f.h; ++y)
        for (int x = 0; x < f.w; ++x) {
            const std::size_t i = static_cast<std::size_t>(y * f.w + x);
            const PlaceCheck* p = place[i];
            if (!p) {
                if (ground[i]) img.set(x, y, gray(*ground[i]));
                else if (unseen_hatch(x, y)) img.set(x, y, kUnseenLine);  // 沒有深度點
                continue;
            }
            // 搜尋位置是核心的輸出，底下沒有深度點（量不到的像素、被擋住）也照樣塗，用中間的灰階疊色
            Rgb c = tint(ground[i].value_or((kNearGray + kFarGray) / 2), p->reason ? kRed : kGreen);
            if (p->reason == SuggestReason::invalid_depth && hatch(x, y)) c = mix(c, kWhite, 0.8);
            if (dimmed(p)) c = mix(c, kWhite, 0.6);
            // 格子的右緣和下緣：下一個像素已經是別的搜尋位置
            const bool edge = (x + 1 < f.w && place[i + 1] != p) || (y + 1 < f.h && place[i + static_cast<std::size_t>(f.w)] != p);
            if (edge) c = grid_line(c);
            img.set(x, y, c);
        }
    const auto to_px = [&f](double fwd, double rgt) { return std::array<double, 2>{f.x_of(rgt), f.y_of(fwd)}; };
    if (view.box) zone_boxes(img, config, center_of(r.suggestion.places[*view.box], f.cell_m), to_px);
    if (view.show_point && r.suggestion.point) {
        zone_boxes(img, config, *r.suggestion.point, to_px);
        mark_point(img, f.x_of(r.suggestion.point->right_m), f.y_of(r.suggestion.point->forward_m));
    }
    nose_arrow(img);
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
        // 範圍的四邊放在推薦點那塊地面的高度（down_m），投影到深度圖
        const DropPoint& pt = *r.suggestion.point;
        const Pose& pose = r.demo->pose;
        zone_boxes(img, config, pt, [&](double fwd, double rgt) {
            double n, e;
            to_world(pose, fwd, rgt, n, e);
            const CameraPoint c = project(pose, config.camera.depth, n, e, pt.down_m);
            return std::array<double, 2>{c.u * kDepthScale, c.v * kDepthScale};
        });
        mark_point(img, (r.suggestion.point->pixel_u + 0.5) * k, (r.suggestion.point->pixel_v + 0.5) * k);
    }
    nose_arrow(img);
    return img;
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
    Image unseen(kSwatch, kSwatch, kWhite);
    for (int y = 0; y < kSwatch; ++y)
        for (int x = 0; x < kSwatch; ++x)
            if (unseen_hatch(x, y) || x == 0 || y == 0 || x == kSwatch - 1 || y == kSwatch - 1) unseen.set(x, y, kUnseenLine);
    unseen.save(dir + "/unseen.ppm");
    Image zone(64, 64, gray(ground));
    const DropPoint center{0, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, std::nullopt};
    // 圖例用 1 m = 22 px，外框剛好放進 64 px
    zone_box(zone, center, 1.25, 2.5, [](double f, double r) { return std::array<double, 2>{32 + r * 22, 32 - f * 22}; });
    zone_box(zone, center, 0.5, 1.2, [](double f, double r) { return std::array<double, 2>{32 + r * 22, 32 - f * 22}; });
    zone.save(dir + "/zone.ppm");
    Image point(24, 24, kWhite);
    mark_point(point, 12, 12);
    point.save(dir + "/point.ppm");
    Image depth(240, kSwatch, kWhite);
    for (int x = 0; x < 240; ++x)
        depth.rect(x, 0, 1, kSwatch, gray(static_cast<int>(std::lround(kFarGray + (kNearGray - kFarGray) * x / 239.0))));
    depth.save(dir + "/depth.ppm");
    Image orange(kSwatch, kSwatch, kOrange);
    orange.save(dir + "/no_depth.ppm");
}

// §8.4 的 margin，照核心 search::choose 的定義：合格位置周圍 (2·rings+1)² 格（含自己）合格的數量，
// 不合格的位置是 0。依 places 的索引。動畫用它演出選點，結果由 ranking 跟核心比對
std::vector<int> margins(const DropSuggestion& s, int rings) {
    std::map<std::pair<int, int>, bool> passed;
    for (const PlaceCheck& p : s.places) passed[{p.forward_cells, p.right_cells}] = !p.reason;
    std::vector<int> out(s.places.size(), 0);
    for (std::size_t i = 0; i < s.places.size(); ++i) {
        if (s.places[i].reason) continue;
        for (int a = -rings; a <= rings; ++a)
            for (int b = -rings; b <= rings; ++b) {
                const auto it = passed.find({s.places[i].forward_cells + a, s.places[i].right_cells + b});
                if (it != passed.end() && it->second) ++out[i];
            }
    }
    return out;
}

long cells_squared(const PlaceCheck& p) {
    return static_cast<long>(p.forward_cells) * p.forward_cells + static_cast<long>(p.right_cells) * p.right_cells;
}

// 合格位置的選點順序：margin 由大到小、格數平方距離由小到大、places 索引由小到大（核心用 <，先出現的贏）
std::vector<std::size_t> ranking(const DropSuggestion& s, const std::vector<int>& margin) {
    std::vector<std::size_t> out;
    for (std::size_t i = 0; i < s.places.size(); ++i)
        if (!s.places[i].reason) out.push_back(i);
    std::sort(out.begin(), out.end(), [&](std::size_t a, std::size_t b) {
        if (margin[a] != margin[b]) return margin[a] > margin[b];
        const long da = cells_squared(s.places[a]), db = cells_squared(s.places[b]);
        return da != db ? da < db : a < b;
    });
    return out;
}

// 動畫的一張影格：畫面、停留時間（1/100 秒，GIF 的單位）
struct Frame {
    MapView view;
    int centiseconds;
};

// 滑框：前 kSlowPlaces 個位置一個一張，之後每張推進的位置數照 (j/M)² 變多，最後停在全部判完
std::vector<Frame> sweep_frames(const DropSuggestion& s) {
    constexpr std::size_t kSlowPlaces = 10;
    constexpr int kSlowCs = 60, kFastFrames = 60, kFastCs = 15, kDoneCs = 150;
    const std::size_t n = s.places.size();
    std::vector<Frame> out;
    auto add = [&](std::size_t shown, int cs) {
        MapView v;
        v.shown = shown;
        v.box = shown - 1;
        v.show_point = false;
        out.push_back({v, cs});
    };
    for (std::size_t i = 1; i <= std::min(kSlowPlaces, n); ++i) add(i, kSlowCs);
    for (int j = 1; j <= kFastFrames && n > kSlowPlaces; ++j) {
        const double t = double(j) / kFastFrames;
        const auto shown = kSlowPlaces + static_cast<std::size_t>(std::lround((n - kSlowPlaces) * t * t));
        if (shown > out.back().view.shown) add(shown, kFastCs);
    }
    MapView done;
    done.show_point = false;
    out.push_back({done, kDoneCs});
    return out;
}

// 選點（§8.4）：先把周圍一圈不全合格的綠格變淡，再只留排第一的，最後標出推薦點
std::vector<Frame> choose_frames(const DropSuggestion& s, const std::vector<int>& margin, const std::vector<std::size_t>& rank,
                                 int full_margin) {
    constexpr int kStepCs = 300;
    std::vector<Frame> out;
    MapView v;
    v.show_point = false;
    v.dimmed.assign(s.places.size(), 0);
    for (std::size_t i = 0; i < s.places.size(); ++i) v.dimmed[i] = !s.places[i].reason && margin[i] < full_margin;
    out.push_back({v, kStepCs});
    for (std::size_t i = 0; i < s.places.size(); ++i) v.dimmed[i] = !s.places[i].reason && i != rank.front();
    v.box = rank.front();
    out.push_back({v, kStepCs});
    v.box.reset();
    v.show_point = true;
    out.push_back({v, kStepCs});
    return out;
}

// 2-pit 的搜尋動畫：dir/fNNNN.ppm 和 dir/frames.txt（每行：檔名、停留時間 1/100 秒，用 tab 分開）。
// 選點跟核心不同時回 false
bool save_animation(const Config& config, const Run& r, const std::string& dir) {
    const DropSuggestion& s = r.suggestion;
    if (!s.point) {
        std::fprintf(stderr, "%s 沒有推薦點，不能做動畫\n", r.demo->name.c_str());
        return false;
    }
    const int rings = config.suggest.neighbor_rings;
    const std::vector<int> margin = margins(s, rings);
    const std::vector<std::size_t> rank = ranking(s, margin);
    const double cell = config.grid.cell_size_m;
    const PlaceCheck& best = s.places[rank.front()];
    if (best.forward_cells * cell != s.point->forward_m || best.right_cells * cell != s.point->right_m) {
        std::fprintf(stderr, "動畫的選點 (%.2f, %.2f) 跟核心的推薦點 (%.2f, %.2f) 不同\n", best.forward_cells * cell,
                     best.right_cells * cell, s.point->forward_m, s.point->right_m);
        return false;
    }
    std::vector<Frame> frames = sweep_frames(s);
    const std::vector<Frame> more = choose_frames(s, margin, rank, (2 * rings + 1) * (2 * rings + 1));
    frames.insert(frames.end(), more.begin(), more.end());
    std::ofstream list(dir + "/frames.txt");
    for (std::size_t i = 0; i < frames.size(); ++i) {
        char name[32];
        std::snprintf(name, sizeof name, "f%04zu", i);
        render_map(config, r, frames[i].view).save(dir + "/" + name + ".ppm");
        list << name << '\t' << frames[i].centiseconds << '\n';
    }
    return true;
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
    for (const Run& r : runs) {
        render_map(config, r).save(out + "/map/" + r.demo->name + ".ppm");
        render_depth(config, r).save(out + "/depth/" + r.demo->name + ".ppm");
        print_result(r);
    }
    save_legend(out + "/legend");
    for (const Run& r : runs)
        if (r.demo->name == "2-pit" && !save_animation(config, r, out + "/anim")) return 1;
    return 0;
}
