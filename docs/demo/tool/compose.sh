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
  label "$f" "${f%.ppm}.png" +60+50 機頭
done
for f in depth/*.ppm; do
  label "$f" "${f%.ppm}.png" +60+50 機頭
done

# 圖例：每一項是色塊＋文字，分三列：判斷地圖、深度圖、兩張都有的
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
item no_depth 量不到的像素
item depth 近 '離相機　遠'
item point 推薦點
item zone 推薦點的判斷範圍（內：投放區，外：加外圈）
title 判斷地圖 t-map.png
title 深度圖 t-depth.png
title 兩張都有 t-both.png
magick -background white t-depth.png item-no_depth.png -gravity center +append row-depth.png
magick -background white t-both.png item-depth.png item-point.png item-zone.png -gravity center +append row-both.png
# legend_with <輸出> [障礙物項目…]：判斷地圖那列只放列出的障礙物
legend_with() {
  local out=$1 obstacles=()
  shift
  for o in "$@"; do obstacles+=("item-$o.png"); done
  magick -background white t-map.png item-ok.png item-bad.png item-invalid.png "${obstacles[@]}" -gravity center +append row-map.png
  magick -background white row-map.png row-depth.png row-both.png -gravity west -append -bordercolor white -border 16 "$out"
}
legend_with ../legend.png block pit  # 單獨的圖例列全部

# 合併版：左深度圖、右判斷地圖，左邊上面是場景說明，下面是圖例；一張圖自己就看得懂
cd ..
mkdir -p combined
declare -A scene=([1-flat]="平地，離地 7.5 m" [2-pit]="正下方 2×2.5 m、深 0.6 m 的坑" [3-rocks]="散落 6 顆 0.5 m 高的石頭"
  [4-building]="4 m 高的建築在左邊，離地 9 m" [5-slope-15deg]="15° 斜坡（上限 10°）" [6-invalid-pixels]="中央一塊深度像素無效（0）"
  [7-pit-noise-yaw]="同一個坑＋2 cm 雜訊、機頭轉 30°、俯仰 3°")
for f in map/*.png; do
  n=$(basename "$f")
  # 合併版的圖例只列這個場景有的凸起、坑（overlay 寫的 legend/<場景>.items）
  mapfile -t obstacles < "legend/${n%.png}.items"
  (cd legend && legend_with "../legend-${n%.png}.png" "${obstacles[@]}")
  w=$(magick identify -format %w "$f")
  magick -background white -font $bold -pointsize 30 -fill '#222' label:"${scene[${n%.png}]}" -gravity west -extent 960x56 h-depth.png
  magick -size ${w}x56 xc:white h-map.png  # 右邊不放標題，留同樣高度讓兩張圖上緣對齊
  magick -background white \( h-depth.png "depth/$n" -append \) \( -size 24x10 xc:white \) \( h-map.png "$f" -append \) +append \
    "legend-${n%.png}.png" -gravity center -append -bordercolor white -border 24 "combined/$n"
done
# 搜尋動畫（2-pit）：每張影格左上加「機頭」，再依 frames.txt 的停留時間組成 GIF。
# frames.txt 每行：檔名、停留時間（1/100 秒），用 tab 分開
if [ -f anim/frames.txt ]; then
  gif_args=()
  while IFS=$'\t' read -r name cs; do
    label "anim/$name.ppm" "anim/$name.png" +60+50 機頭
    gif_args+=(-delay "$cs" "anim/$name.png")
  done < anim/frames.txt
  magick -loop 0 "${gif_args[@]}" -layers Optimize anim/2-pit.gif
fi
