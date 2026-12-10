# 展示圖：合成深度＋推薦的判斷結果

2026-12-10 產生。合成深度（`src/synthetic`）餵進判斷核心 `DecisionCore`，按一次「推薦」，把結果畫出來。總覽是 [overview.png](overview.png)。

- 左：降採樣後的深度 160×120，越亮越近，上方是機頭；橘色是無效像素，黃圈是推薦點
- 右：由上往下看的每個搜尋位置（`DropSuggestion.places`），每格 0.25 m，＋是機身正下方；顏色是該位置的判斷，深色是 Z＋外圈有格子沒有深度點（看不到）

| 圖 | 場景 | 結果 |
| -- | ---- | ---- |
| [1-flat](1-flat.png) | 平地，離地 7.5 m | 推薦正下方 |
| [2-pit](2-pit.png) | 正下方 2×2.5 m、深 0.6 m 的坑 | 推薦往後 2.75 m（§8.4 要周圍也合格，所以比剛好合格的 2.5 m 多退一格） |
| [3-rocks](3-rocks.png) | 6 顆 0.5 m 高的石頭 | 推薦避開石頭的空地 |
| [4-building](4-building.png) | 4 m 高的建築，離地 9 m | 地面超過推薦最遠距離 8 m（`too_high`），推薦屋頂 |
| [5-slope-15deg](5-slope-15deg.png) | 15° 斜坡 | 找不到：近側 `terrain`、遠側 `too_high`，後者較多（§8.6） |
| [6-invalid-pixels](6-invalid-pixels.png) | 中央一塊深度像素是 0 | `agl` 是 null，推薦外圍的點 |
| [7-pit-noise-yaw](7-pit-noise-yaw.png) | 同 2，加 2 cm 雜訊、機頭 30°、俯仰 3° | 推薦往後 3.0 m |

畫面邊緣一圈是 `terrain`：那些位置外圈外面一格超出視野，照 §6.2 規則 B 判 `hole`。

用的是 `config/dev_board.json` 當時的參數；參數或核心改了，結果會跟圖不一樣。重新產生（要先編好 `pc-release`，裝 ImageMagick 和 Noto Sans CJK TC）：

```bash
bash docs/demo/tool/make.sh
```

工具在 [tool/](tool/)，只是展示用：不在 CMake 和 CI 裡，也不屬於 CODING_STANDARDS A-1 的模組。
