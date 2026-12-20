# 展示圖：Gazebo 九宮格場景＋推薦的判斷結果

2026-12-20 產生，給投影片用。用 Gazebo 組的場景和機型（[rescue-drone-sim](https://github.com/ian970319ian-oss/rescue-drone-sim) 的 `rescue_lesson3`、`x500_rescue`），讓無人機靜止懸停在起飛點上方，相機離地 7.5 m。Gazebo 拍的深度幀降採樣成 160×120 之後交給判斷核心 `DecisionCore`，按一次「推薦」，畫法跟 [合成深度的展示圖](../README.md) 一樣。

[out/](out/) 裡的檔案：

| 檔案 | 內容 |
| ---- | ---- |
| `combined.png` | 合併版：Gazebo 場景（從後上方看）、深度圖、判斷地圖，下面是圖例 |
| `scene.png` | Gazebo 觀察相機從後上方拍的場景，左上的小飛機就是無人機 |
| `rgb.png` | 無人機朝下的彩色相機，範圍跟深度圖一樣（hfov 60°），可以跟判斷地圖並排對照 |
| `depth.png`、`map.png` | 深度圖、判斷地圖（單張） |
| `search.gif` | 推薦的搜尋過程動畫 |

## 結果

`agl` 7.50 m，推薦**正下方**。

九宮格每一格的判斷（畫面上方是機頭，朝世界 +X）：

| 左（+Y） | 中 | 右（−Y） |
| -------- | -- | -------- |
| 瓦礫堆：不可投 | 平坦空地：可投 | 水池：**可投**（見下方） |
| 斜坡：不可投 | 起飛點：可投，推薦點在這裡 | 走動的人：不可投 |
| 倒塌的牆：不可投 | 小碎石：有些位置可投 | 車：不可投 |

口頭說明可能會被問到的地方：

- **為什麼推薦正下方，不是 Gazebo 組說的「中上」那格**：起飛點那格也是平地。spec §8.4 選水平距離最近的合格位置，所以選正下方。要換別的點，用「換一個」排除這個點附近 2 m。
- **水池判成可投**：水面在深度上是平的，只看深度分不出來，是已知限制。Gazebo 組的 README 也寫到這一點。
- **小碎石有些位置可投**：碎石只有 8～20 cm 高，比粗糙度門檻 0.1 m 高的石頭不夠密時，就會有位置通過。這格用來看門檻設得好不好。
- **人**：Gazebo 的 actor 沒有碰撞，但深度相機看得到，所以人站的地方是凸起，判成不可投。拍的那一刻人在哪裡，每次跑都不一樣。

## 跟實際飛行的差別

- 沒有 PX4，無人機是固定在空中的靜止模型：沒有傾斜、沒有晃動，也沒有走網路（TCP、MAVLink、UDP）。展示的是「Gazebo 深度 → 降採樣 → 判斷核心」這一段。
- 深度沒有加雜訊（Gazebo 組的機型沒有加，G7）。
- 設定檔是 [dev_board.json](dev_board.json)，跟 `config/dev_board.json` 只差相機：hfov 60°、near 0.2 m。`t_cam` 填 0，因為工具直接把相機的位置當成機身位置。相機實際在機身下方 0.15 m；水平懸停時，這個差別不影響推薦點的水平位置。

## 重新產生

要先建 Docker image，編好 `pc-release`，裝 ImageMagick 和 Noto Sans CJK TC：

```bash
docker build -t rescue-gz docs/demo/gazebo
bash docs/demo/gazebo/make.sh
```

- [Dockerfile](Dockerfile)：Ubuntu 24.04＋Gazebo Jetty（跟 Gazebo 組同版本），加上 PX4 的 x500 模型和 rescue-drone-sim。
- [make_world.py](make_world.py)：在九宮格場景裡補上系統插件（PX4 平常會自己載入）、靜止的 `x500_rescue` 和觀察相機。
- [capture.py](capture.py)：在容器裡從 Gazebo 各拿一張深度、朝下彩色、觀察相機的畫面。
- [make.sh](make.sh)：開容器拍照，再用 `docs/demo/tool/overlay.cpp --gazebo` 畫圖、`compose.sh` 組合併版。
- 第一次跑時 Gazebo 會從 Fuel 下載走動的人的模型（約 40 MB），快取在 `~/.cache/rescue-gz/fuel`。
- 容器要用 `/dev/dri` 讓內顯算深度相機，筆電的 Intel 內顯就可以。
- 模型原點離地要設成「相機離地 − 0.09 m」：x500 的 `base_link` 在模型原點上方 0.24 m，相機在 `base_link` 下方 0.15 m。拍到的 `agl` 剛好 7.50 m，驗證了這個換算。
