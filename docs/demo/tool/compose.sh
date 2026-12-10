#!/bin/bash
set -e
cd "$1"
declare -A T=([1-flat]="平地，離地 7.5 m" [2-pit]="正下方 2×2.5 m、深 0.6 m 的坑" [3-rocks]="散落 6 顆 0.5 m 高的石頭" [4-building]="4 m 高的建築在左邊，離地 9 m" [5-slope-15deg]="15° 斜坡（上限 10°）" [6-invalid-pixels]="中央一塊深度像素無效（0）" [7-pit-noise-yaw]="同一個坑＋2 cm 雜訊、機頭轉 30°、俯仰 3°")
for n in "${!T[@]}"; do
  magick $n.ppm -background white \
   \( -size 1124x40 xc:white -font Noto-Sans-CJK-TC-Medium -pointsize 24 -fill '#222' -gravity west -annotate +4+0 "${T[$n]}" \) +swap -append \
   \( -size 1124x36 xc:white -font Noto-Sans-CJK-TC -pointsize 19 -fill '#444' -gravity west -annotate +4+0 "$(cat $n.txt)" \) -append \
   -bordercolor white -border 12 $n.png
done
magick -size 1148x56 xc:white -font Noto-Sans-CJK-TC -pointsize 17 \
 -fill '#2ea043' -draw 'rectangle 12,18 32,38' -fill '#222' -annotate +40+34 'ok 合格' \
 -fill '#d64541' -draw 'rectangle 130,18 150,38' -fill '#222' -annotate +158+34 'terrain 地形不合格' \
 -fill '#8c8c8c' -draw 'rectangle 320,18 340,38' -fill '#222' -annotate +348+34 'invalid_depth' \
 -fill '#8957e5' -draw 'rectangle 480,18 500,38' -fill '#222' -annotate +508+34 'too_high（> 8 m）' \
 -fill '#1e1e24' -draw 'rectangle 680,18 700,38' -fill '#222' -annotate +708+34 '看不到（沒有深度點）' \
 -stroke '#ffd600' -strokewidth 3 -fill none -draw 'circle 905,28 915,28' -stroke none -fill '#222' -annotate +925+34 '推薦點' \
 -fill '#ff8c00' -draw 'rectangle 1010,18 1030,38' -fill '#222' -annotate +1038+34 '無效像素' legend.png
magick -size 1148x64 xc:white -font Noto-Sans-CJK-TC -pointsize 16 -fill '#555' \
 -annotate +12+24 '左：降採樣後的深度 160×120（越亮越近，上方是機頭）　右：由上往下看的搜尋位置（每格 0.25 m，＋ 是機身正下方，範圍 ±8 m）' \
 -annotate +12+50 '合成深度（src/synthetic）餵進判斷核心 DecisionCore，按一次「推薦」的結果' note.png
for n in "${!T[@]}"; do magick $n.png legend.png -append $n.png; done
magick note.png 1-flat.png 2-pit.png 3-rocks.png 4-building.png 5-slope-15deg.png 6-invalid-pixels.png 7-pit-noise-yaw.png -background white -append overview.png
