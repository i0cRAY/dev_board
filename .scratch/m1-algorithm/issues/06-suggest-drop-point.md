# 06: 推薦投放點

Status: ready-for-agent
Closed: 2026-11-29
Blocked by: 04

**What to build:** 操作員按「推薦」，核心掃過畫面上所有位置，回傳最近而且周圍也合格的投放點和全部座標欄位；找不到時回傳原因和各原因的數量。

**Seams:** 判斷核心

- [x] 前置檢查、搜尋範圍、選點、輸出欄位、找不到的原因照 dev_board_spec §8.2～8.6；margin 和距離都相同時用固定順序，距離用格數的整數平方比較
- [x] 診斷資料有每個位置的中心、判斷、外圈外面一格是否都有點，不進 §9.2 的欄位
- [x] 平地 7.5 m，roll 0°／3°／4.9°，雜訊 0 和 2 cm：誤擋 ≤ 5%（只算外圈外面一格也都有點的位置）
- [x] 平地 7.4 m 水平、roll 3°、pitch 3°、`t_cam` 往右 0.15 m：搜尋到的位置集合跟測試用幾何算的相同（傾斜時排除離格線 5 mm 內像素影響的位置）；水平且 `t_cam` = 0 時前後左右對稱
- [x] 機頭朝北、東、南、西，`north`、`east`、`down` 照公式；姿態時間夾住幀時間時 yaw 179° 到 −179° 的中間 → ±180°、170° 到 −170° 的 1/4 → 175°（從世界座標觀察）
- [x] 穿過 (`pixel_u`, `pixel_v`) 中心的射線落點跟 Z 中心差小於一個像素的寬度；u、v 是捨去後的整數
- [x] 正下方有 2 × 2 × 1 m 的坑：選到 margin 滿分中最近的；寬 2.75 m 的長條屋頂（高 10 m、離屋頂 7.5 m）：選到 margin 最大再比距離的
- [x] 到處是坑：`terrain`，`counts` 四個原因都列、數量跟診斷一致
- [x] 12、18 m `too_high`；25 m `invalid_depth` 且 `agl` 空的；傾角 6° `tilted`（`agl` 照常有值）；視野放不下 → `too_low`
- [x] 正下方像素改成 0、旁邊平地：找得到，`height_diff_m` 是空的
- [x] 同一份資料推薦兩次結果相同
- [x] `pc-release` 記錄 7.5 m 平地的推薦時間，寫在這張 ticket 的 Comments，只當參考
- [x] `pc-debug`、`pc-release`、`h1v1`＋qemu 測試通過

## Comments

2026-11-26（03 留下的事）：03 的 `on_attitude` 對 roll、pitch 超過 ±(π + 1e-6)（含 NaN、inf）的姿態整筆不收。06 開始用 yaw 和位置的值，要用同樣的上限檢查 yaw（機頭朝南時 yaw 在 ±π，float 的 π 比 double 的大一點，所以不能用剛好 π 當上限），位置、速度檢查是不是有限值，一樣整筆不收，並補測試（含 yaw = float 的 ±π 要收）。

2026-11-28（05 做了一部分）：05 的 `on_position` 已經檢查 `vx`、`vy` 是有限值（不是就整筆不收），也有測試。06 只要再補 north、east、down 和 yaw 的檢查。

2026-11-28（05 review 的 ST5）：確認的 1.5 秒期限在每個事件開頭用 `expire(now)` 檢查。06 新增 `on_suggest_request`（或其他事件）時也要加這一行，並在 `tests/test_drop_check.cpp` 的「drop check: every event answers no_depth once 1.5 s have passed」補一個 SUBCASE。

2026-11-29（實作）：
- 介面：`on_suggest_request(SuggestRequest, now)` 回 `Results::drop_suggestion`。找到時位置欄位放在 `DropSuggestion::point`（`DropPoint`），找不到時 `point` 是空的、`counts` 固定列 `too_high`、`invalid_depth`、`terrain`、`excluded`。診斷資料 `places` 只列有搜尋的位置（Z＋外圈有 0 個點細格的位置照 §8.3 跳過、不列）。`SuggestRequest` 還沒有 `exclude_last`，`excluded` 一律是 0（07）。
- 推薦用的細格涵蓋整幀的落點，只到水平 2·`far_m`（已補進 dev_board_spec §5 第 7 步）；drop_check 和 `agl` 照舊只建正下方 12×12 格。最新一幀連同內插好的姿態、位置留著，按「推薦」時才建整幀的細格。2D 前綴和沒有做：每個位置只合併 16 格，暴力版夠快（下一點）。
- 平手的固定順序：margin、距離都相同時取 `forward_cells`、`right_cells` 由小到大先到的。
- margin 把自己也數進去（候選位置都合格，每個都多 1，選的結果相同，測不出差別）；yaw 內插少套外層的 `wrap`（只拿來算 cos、sin）。
- 最新一幀內插不到時直接回 `no_px4`，等 100 ms、等下一個能用的幀最多 500 ms、資料超過 500 ms 的過期都留給 08。
- 誤擋：平地 7.5 m、roll 0°／3°／4.9°、雜訊 0 和 2 cm 都是 0／約 1500 個位置（QA 另外換 pitch 和種子共 15 組也都是 0）；9° 斜面 6.5 m 也是 0。
- **推薦時間（`pc-release`，這台 PC：i5-1340P，只量 `on_suggest_request`，只當參考）**：7.5 m 平地約 7 ms（50 次的中位數 7.1 ms，最小 5.2 ms）；QA 量到 18 m（幾乎都是 `too_high`）約 12 ms。qemu 下約 100 ms，不代表實機。
- 測不到、留著的程式（mutation 仍是綠的）：§8.6 第 4 步的平手順序（`terrain` > `invalid_depth` > `too_high` > `excluded`），見 review 的 ST1。
- 時間：`pc-debug` 完整測試約 2 分鐘（推薦的誤擋、位置集合測試約 20 秒）；`pc-release` 約 6 秒；`h1v1`＋qemu 約 90 秒。
- QA 觀察（不違反 spec）：§8.2 的 `too_low` 只看公式 `2·agl·tan(vfov/2) < Zw + 2r`，公式放得下但對齊細格後一個位置都擺不進去時會回 `invalid_depth`（所有位置被跳過），跟 §8.6 第 3 步「視野放不下任何一個位置」的字面有出入；窗口很窄（1.756～1.77 m）。

2026-11-29（review）：ST2、ST3、ST4、ST6 用 `refactor:` 修好；SP1、follow-up 的 SP2／AD1 補進 dev_board_spec §5 第 7 步。ST1（平手順序沒有測試）、ST5（格子座標有三種寫法）問使用者中。

2026-11-29（使用者決定 ST1、ST5 都選 O1）：
- ST1：§8.6 第 4 步的平手順序（`src/core/search.cpp` 的 `most_common`）不加測試。用場景很難造出兩種原因數量剛好相同（對稱場景中間那排總會讓一邊多一個），直接測 `search::most_common` 又違反「不測內部」；規則只有三行，讀程式就看得懂。之後的 review 不用再提。
- ST5：格子座標的三種寫法（`terrain::Zone{cx, cy}`、`PlaceCheck{forward_cells, right_cells}`、`choose` 裡的 `std::pair<int, int>`）和 `x_begin`…`y_end` 維持現狀。`forward_cells`、`right_cells` 對應 §9.2 的 forward/right；`Zone` 在內部的 `terrain.h`，公開型別不該依賴它；合成一個型別要改公開介面。之後的 review 不用再提。

2026-11-29（關閉）：Merged in https://github.com/i0cRAY/dev_board/pull/8.
