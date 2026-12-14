#!/bin/bash
# 把 overlay 輸出的 PPM 加上文字、轉成 PNG：$1 是 overlay 的輸出目錄（map/ depth/ legend/）
set -e
cd "$1"
font=Noto-Sans-CJK-TC
bold=Noto-Sans-CJK-TC-Bold

# 白字加黑邊，深淺底圖上都看得到。用法：label <輸入> <輸出> <位置> <文字> [<位置> <文字>]…
label() {
  local in=$1 out=$2 args=()
  shift 2
  while [ $# -gt 0 ]; do
    args+=(-stroke '#141414' -strokewidth 5 -annotate "$1" "$2" -stroke none -annotate "$1" "$2")
    shift 2
  done
  magick "$in" -font $bold -pointsize 26 -fill white "${args[@]}" "$out"
}

for f in map/*.ppm; do
  h=$(magick identify -format %h "$f")
  label "$f" "${f%.ppm}.png" +60+50 機頭 +24+$((h - 44)) '2 m'
done
for f in depth/*.ppm; do
  label "$f" "${f%.ppm}.png" +60+50 機頭
done

# 圖例：每一項是色塊＋文字，兩列分別是判斷地圖和深度圖
cd legend
text() { magick -background white -font $font -pointsize 28 -fill '#222' label:"$1" "$2"; }
gap() { magick -size ${1}x10 xc:white "$2"; }
gap 12 g12.png
gap 44 g44.png
item() {  # item <色塊> <右邊的文字> [左邊的文字]
  local parts=()
  if [ -n "$3" ]; then text "$3" "l-$1.png"; parts+=("l-$1.png" g12.png); fi
  text "$2" "r-$1.png"
  magick -background white "${parts[@]}" "$1.ppm" g12.png "r-$1.png" g44.png -gravity center +append "item-$1.png"
}
title() { magick -background white -font $bold -pointsize 28 -fill '#222' label:"$1" -gravity west -extent 150x70 "$2"; }
item ok 可投
item bad 不可投
item invalid 深度量不到
item block 凸起（石頭、建築）
item pit 坑
item height 高 '地面高度　低'
item depth 近 遠
item no_depth 量不到的像素
item point 推薦點（兩張都有）
title 判斷地圖 t-map.png
title 深度圖 t-depth.png
magick -background white t-map.png item-ok.png item-bad.png item-invalid.png item-block.png item-pit.png item-height.png -gravity center +append row-map.png
magick -background white t-depth.png item-depth.png item-no_depth.png item-point.png -gravity center +append row-depth.png
magick -background white row-map.png row-depth.png -gravity west -append -bordercolor white -border 16 ../legend.png
