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
for f in scene/*.ppm; do
  # Gazebo 的截圖（docs/demo/gazebo）沒有 .label，不加字
  if [ -f "${f%.ppm}.label" ]; then label "$f" "${f%.ppm}.png" "$(cat "${f%.ppm}.label")" 機頭; else magick "$f" "${f%.ppm}.png"; fi
done

# 圖例：每一項是色塊＋文字，分三欄，各在拍攝示意、深度圖、判斷地圖的正下方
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
title() { magick -background white -font $bold -pointsize 28 -fill '#222' label:"$1" -gravity west -extent 180x70 "$2"; }
item cell 一格：投放區中心放在格子中心時的判斷結果
item ok 可投
item bad 不可投
item invalid 深度量不到
item unseen 沒拍到
item no_depth 量不到的像素
item depth 近 '離相機　遠'
item scene_seen 相機拍到的地面
item scene_unseen 沒拍到的地面
item scene_rim 視野邊緣
item point 推薦點
item zone 推薦點的判斷範圍（內：投放區，外：加外圈）
title 判斷地圖 t-map.png
title 深度圖 t-depth.png
title "${SCENE_TITLE:-拍攝示意}" t-scene.png  # Gazebo 的展示圖（docs/demo/gazebo）左欄是截圖
# 一張圖一欄，排在那張圖的正下方：寬度跟圖一樣（960）、欄跟欄之間 24 px，跟合併版的圖一樣排。
# 遠近、推薦點深度圖和地圖都有，兩欄各列一次，每張圖自己的圖例就是完整的（判斷範圍只有地圖有）
column() {  # column <輸出> <標題圖> <項目>…
  local out=$1 parts=()
  shift
  for p in "$@"; do parts+=("$p" vgap.png); done
  magick -background white "${parts[@]}" -gravity west -append "$out"
}
magick -size 10x14 xc:white vgap.png
# legend_strip <輸出> <項目清單> [高度]：清單每行「欄 項目」（overlay 寫的 <場景>.items），三欄並排；
# 給高度時補白到那個高度，每張合併版才會一樣大
legend_strip() {
  local out=$1 list=$2 h=${3:-0}
  for c in scene depth map; do
    mapfile -t items < <(awk -v c=$c '$1 == c { print "item-" $2 ".png" }' "$list")
    column col-$c.png t-$c.png "${items[@]}"
  done
  if [ "$h" -eq 0 ]; then
    for c in scene depth map; do h=$(( $(magick identify -format %h col-$c.png) > h ? $(magick identify -format %h col-$c.png) : h )); done
  fi
  for c in scene depth map; do
    magick col-$c.png -background white -gravity northwest -splice 24x0 -extent 960x$h col-$c-w.png  # 左邊內縮 24 px
  done
  magick -background white col-scene-w.png \( -size 24x10 xc:white \) col-depth-w.png \( -size 24x10 xc:white \) col-map-w.png \
    -gravity north +append "$out"
}
# 單獨的圖例列全部
printf '%s\n' 'scene scene_seen' 'scene scene_unseen' 'scene scene_rim' 'depth no_depth' 'depth depth' 'depth point' \
  'map cell' 'map ok' 'map bad' 'map invalid' 'map unseen' 'map depth' 'map point' 'map zone' > all.items
legend_strip ../legend.png all.items

# 合併版：拍攝示意、深度圖、判斷地圖由左到右，左邊上面是場景說明，下面是圖例；一張圖自己就看得懂
cd ..
mkdir -p combined
declare -A scene=([1-flat]="平地，離地 7.5 m" [2-pit]="正下方 2×2.5 m、深 0.6 m 的坑" [3-rocks]="散落 6 顆 0.5 m 高的石頭"
  [4-building]="4 m 高的建築在左邊，離地 9 m" [5-slope-15deg]="15° 斜坡（上限 10°）" [6-invalid-pixels]="中央一塊深度像素無效（0）"
  [7-pit-noise-yaw]="同一個坑＋2 cm 雜訊、機頭轉 30°、俯仰 3°" [gazebo-grid]="Gazebo 九宮格場景，相機離地 7.5 m")
legend_h=$(magick identify -format %h legend.png)
for f in map/*.png; do
  n=$(basename "$f")
  # 合併版的圖例只列這個場景有出現的項目，高度補到跟完整的圖例一樣
  (cd legend && legend_strip "../legend-$n" "${n%.png}.items" "$legend_h")
  w=$(magick identify -format %w "$f")
  magick -background white -font $bold -pointsize 30 -fill '#222' label:"${scene[${n%.png}]}" -gravity west -extent 960x56 h-scene.png
  magick -size ${w}x56 xc:white h-blank.png  # 其他兩欄不放標題，留同樣高度讓三張圖上緣對齊
  magick -background white \( h-scene.png "scene/$n" -append \) \( -size 24x10 xc:white \) \( h-blank.png "depth/$n" -append \) \
    \( -size 24x10 xc:white \) \( h-blank.png "$f" -append \) +append \
    "legend-$n" -gravity center -append -bordercolor white -border 24 "combined/$n"
done
# 搜尋動畫（2-pit）：每張影格左上加「機頭」，有淡綠格的影格在下方空白處加淡綠的說明，再依 frames.txt 的停留時間組成 GIF。
# frames.txt 每行：檔名、停留時間（1/100 秒）、有淡綠格時是 dim 否則是 -，用 tab 分開
if [ -f anim/frames.txt ]; then
  gif_args=()
  while IFS=$'\t' read -r name cs dim; do
    label "anim/$name.ppm" "anim/$name.png" +60+50 機頭
    if [ "$dim" = dim ]; then
      magick "anim/$name.png" legend/dim.ppm -geometry +67+664 -composite \
        -font $font -pointsize 26 -fill '#222' -annotate +127+698 '淡綠：本身可投，但旁邊有不可投的格子，飛過去停不準可能投偏' "anim/$name.png"
    fi
    gif_args+=(-delay "$cs" "anim/$name.png")
  done < anim/frames.txt
  magick -loop 0 "${gif_args[@]}" -layers Optimize anim/2-pit.gif
fi
