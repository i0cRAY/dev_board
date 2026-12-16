#!/bin/bash
# 重新產生 docs/demo/ 的圖。從專案根目錄執行，要先編好 pc-release（README）和裝 ImageMagick、Noto Sans CJK TC。
# 這支工具只是展示用，不在 CMake 裡，也不在 CODING_STANDARDS A-1 的模組裡；只用核心的公開介面和 synthetic。
set -e
root="$(cd "$(dirname "$0")/../../.." && pwd)"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
cd "$root"
g++ -std=c++17 -O2 -ffp-contract=off -Wall -Wextra -Wpedantic -Wshadow -Isrc -isystem third_party \
    docs/demo/tool/overlay.cpp build/pc-release/libsynthetic_depth.a build/pc-release/libdev_board_core.a \
    build/pc-release/libdepth_downsample.a -o "$work/overlay"
mkdir -p "$work/map" "$work/depth" "$work/scene" "$work/legend" "$work/anim"
"$work/overlay" config/dev_board.json "$work"
bash docs/demo/tool/compose.sh "$work"
# 去掉 PNG 裡的建立時間，重跑時沒改東西就不會有 diff
magick mogrify -strip -define png:exclude-chunk=date,time "$work"/map/*.png "$work"/depth/*.png "$work"/scene/*.png "$work"/combined/*.png "$work/legend.png"
mkdir -p docs/demo/map docs/demo/depth docs/demo/scene docs/demo/combined
cp "$work"/combined/*.png docs/demo/combined/
cp "$work"/map/*.png docs/demo/map/
cp "$work"/depth/*.png docs/demo/depth/
cp "$work"/scene/*.png docs/demo/scene/
cp "$work/legend.png" docs/demo/
mkdir -p docs/demo/animation
cp "$work/anim/2-pit.gif" docs/demo/animation/
# 除錯用：DEMO_KEEP 有值時把中間檔複製過去。路徑要還不存在，不會刪掉任何東西
if [ -n "$DEMO_KEEP" ]; then
  if [ -e "$DEMO_KEEP" ]; then echo "DEMO_KEEP=$DEMO_KEEP 已經存在，換一個還不存在的路徑" >&2; exit 1; fi
  cp -r "$work" "$DEMO_KEEP"
fi
