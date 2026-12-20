#!/bin/bash
# 用 Gazebo 組的九宮格場景產生展示圖（docs/demo/gazebo/README.md）。從專案根目錄執行，要先：
#   docker build -t rescue-gz docs/demo/gazebo
#   編好 pc-release，裝 ImageMagick、Noto Sans CJK TC（跟 docs/demo/tool/make.sh 一樣）
set -e
root="$(cd "$(dirname "$0")/../../.." && pwd)"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
cd "$root"
name=gazebo-grid
camera_height_m=7.5
# 模型原點離地 = 相機離地 − 0.09 m：x500 的 base_link 在模型原點上方 0.24 m（x500_base 的 <pose>），
# 相機在 base_link 下方 0.15 m（x500_rescue）。拍到的正下方深度約 7.5 m 驗證了這個換算
model_height_m=$(echo "$camera_height_m - 0.09" | bc)
yaw_deg=90           # PX4 生成的無人機機頭朝世界 +X，就是 east（NED 的 yaw 90°）

# 1. 在容器裡開 Gazebo（不開視窗，用內顯算深度），各拍一張存到 $work/gz
mkdir -p "$work/gz" "$HOME/.cache/rescue-gz/fuel"  # Fuel 的快取：走動的人的模型只下載一次
docker run --rm --device /dev/dri --group-add "$(getent group render | cut -d: -f3)" --group-add "$(getent group video | cut -d: -f3)" \
  -v "$HOME/.cache/rescue-gz/fuel:/root/.gz/fuel" -v "$root/docs/demo/gazebo:/demo:ro" -v "$work/gz:/out" rescue-gz bash -c "
    set -e
    python3 /demo/make_world.py /opt/rescue/worlds/rescue_lesson3.sdf /tmp/world.sdf $model_height_m
    gz sim -s -r --headless-rendering /tmp/world.sdf > /out/gz.log 2>&1 &
    python3 /demo/capture.py /out
    kill %1
    chmod a+rw /out/*"

# 2. 降採樣、交給判斷核心按一次推薦，畫判斷地圖、深度圖、搜尋動畫
g++ -std=c++17 -O2 -ffp-contract=off -Wall -Wextra -Wpedantic -Wshadow -Isrc -isystem third_party \
    docs/demo/tool/overlay.cpp build/pc-release/libsynthetic_depth.a build/pc-release/libdev_board_core.a \
    build/pc-release/libdepth_downsample.a -o "$work/overlay"
mkdir -p "$work/map" "$work/depth" "$work/scene" "$work/legend" "$work/anim"
read -r w h < "$work/gz/depth.txt"
"$work/overlay" docs/demo/gazebo/dev_board.json "$work" --gazebo $name "$work/gz/depth.f32" "$w" "$h" $camera_height_m $yaw_deg
cp "$work/gz/observer.ppm" "$work/scene/$name.ppm"

# 3. 加字、組合併版（跟合成深度的展示圖用同一支）
SCENE_TITLE="Gazebo 場景" bash docs/demo/tool/compose.sh "$work"
out=docs/demo/gazebo/out
mkdir -p "$out"
magick "$work/gz/rgb.ppm" -resize 960x720 "$out/rgb.png"
cp "$work/combined/$name.png" "$out/combined.png"
cp "$work/map/$name.png" "$out/map.png"
cp "$work/depth/$name.png" "$out/depth.png"
cp "$work/scene/$name.png" "$out/scene.png"
[ -f "$work/anim/2-pit.gif" ] && cp "$work/anim/2-pit.gif" "$out/search.gif"
magick mogrify -strip -define png:exclude-chunk=date,time "$out"/*.png
