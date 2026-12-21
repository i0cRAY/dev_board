# 01: 相機參數改成 Gazebo 組的值（hfov 60°、near 0.2 m）

Status: needs-info
Category: enhancement

**為什麼：** `config/dev_board.json` 的相機是暫定的 hfov 87°、near 0.1 m（G4）。Gazebo 組的 `x500_rescue` 實際是 hfov 60°、near 0.2 m（2026-12-20 用 `docs/demo/gazebo/` 拍照時確認，那次另外用 `docs/demo/gazebo/dev_board.json`）。M6 接 Gazebo 前，主設定檔要改成真的值，不然像素和公尺的換算會錯。

**What to build:** 設定檔改成 60°／0.2 m，照 60° 重新手算測試的期望值（E-1），spec 和文件裡依 87° 算出來的數字一起改。

**卡住的地方（needs-info）：** 先問 PX4 組投放高度能不能設在 4～5 m。60° 時 vfov 約 46.8°，照 §11 的公式 `(Zw/2 + r) / tan(vfov/2 − 5°)`，r = 0.75 m 的投放高度下限約 3.75 m，建議 ≥ 4 m；`drop_max_height` 是 5 m，可投的高度只剩約 1 m。不行的話要另外決定：放寬 `drop_max_height`、縮小外圈，或換相機。這個答案決定 §11、§14 和 drop_check 測試用的高度。

## 驗收條件

### 設定檔

- [ ] `config/dev_board.json`：depth `fx`、`fy` 138.5641，rgb `fx`、`fy` 554.2563，`near_m` 0.2；第 14 行註解改成 60° 和出處

### 測試（2026-12-21 用 60° 的設定跑：337 個裡 21 個失敗，期望值照 60° 手算，不能貼輸出）

- [ ] `test_config.cpp:38` shipped config matches §11：`near_m == 0.1` 改成新值
- [ ] `test_config.cpp:318、324` 最寬的外圈、水平視野：例子照 87° 算「剛好看得到」，重選
- [ ] `test_config.cpp:332、339` 320×240、內參四捨五入：寫死的 depth `fx`（168.6048、84.30）照新的 rgb `fx` 換算
- [ ] `test_drop_check.cpp:263、971` 太低看不到 Z＋外圈、0.5 m 台階：3 m 高在 60° 時已經太低
- [ ] `test_drop_check.cpp:525、539` 躺著的人、100 個小坑漏判率：用的 3～4 m 高度跟著改
- [ ] `test_drop_check.cpp:885、900、916、936` 無效像素、點數不足、20 百分位、扣掉坑的格子：照 87° 算的每格像素數要重算
- [ ] `test_height.cpp:66、89` `agl` 要一半以上格子有值、奇數格取中間：同上
- [ ] `test_suggest.cpp:101` 太低放不下 Z＋外圈：邊界改成 60° 的約 2.89 m（`2.5 / (2·tan 23.41°)`）
- [ ] `test_suggest.cpp:166、315、759` 平地、9° 斜坡誤擋率、搜尋範圍：「位置 > 1000 個」在 60° 時只有約 430 個
- [ ] `test_suggest.cpp:392、450` 世界座標跟著機頭、yaw 內插：測試的推薦點超出新的搜尋範圍
- [ ] `test_exclusion.cpp:387` 全部被排除時回報 `excluded`：同上
- [ ] `test_stale_data.cpp:336` 姿態晚 90 ms 仍有結果：原因還沒看，改之前先查
- [ ] `pc-debug`、`pc-release`、`h1v1`＋qemu 全過（E-5）

### spec（`dev_board_spec.md`）

- [ ] §2：near～far 0.1～20 m → 0.2～20 m
- [ ] §8.2：「vfov 71°、約 1.8 m 以下 `too_low`」→ vfov 約 46.8°、約 2.9 m
- [ ] §8.3：視野規模 15.2 × 11.4 m、約 1,800 個位置 → 8 m 高約 9.2 × 6.9 m、約 500 個位置
- [ ] §8.7：運算量的位置數跟著改
- [ ] §10：`p(h)` 的例子（10 m 約 0.12 m → 約 0.072 m）、每格點數表、8 m 上限的理由（點數變多，要不要放寬另外決定，不在這張 issue 改）
- [ ] §11：near 0.2 m；hfov 60°（出處 `x500_rescue`）；投放高度下限表照 60° 重算（r = 1.25 m 超過 5 m，標成不可行）
- [ ] §13：投放高度建議、near 的問題改成已答
- [ ] §14：「沒寫高度就是離地 3 m」改成 PX4 組回答後的高度，各場景的高度一起看

### 其他文件

- [ ] `discussion.md` G4：寫上答案和日期
- [ ] `docs/manual-tests.md`：§14 的高度改了的話跟著改
- [ ] `docs/demo/`：用 `docs/demo/tool/make.sh` 重產合成深度的展示圖，README 的結果表照新結果改（坑的場景原本「往後 2.75 m」，60° 時前後只搜到約 ±2.0 m，可能變成找不到）

## 不用改

- 核心和 `link` 的程式：內參、near 都從設定檔讀
- `test_synthetic_scenes`：60° 也全過
- `docs/demo/gazebo/` 的展示圖：本來就是 60°

## Comments

### 2026-12-21：影響評估

- 在 scratchpad 複製一份設定檔，只改內參和 `near_m`，用 `build/pc-release/tests/dev_board_tests` 跑：337 個測試 21 個失敗（42 個 assertion），清單就是上面「測試」那一節。原本的設定 337 個全過。60° 的設定載入時的檢查會過，主程式照樣能啟動。
- 行為的變化（7.5 m 高）：地面視野從約 14.2 × 10.7 m 變成約 8.7 × 6.5 m；推薦點的搜尋範圍從左右約 ±5.9 m、前後約 ±4.1 m 變成約 ±3.1 m、±2.0 m；8 m 高時每格點數從約 7 變成約 19。
- 投影片（CV 簡報草稿）第 4、5 頁用的是 87° 的合成深度展示圖，這張改完後要換圖或改用 Gazebo 的展示圖。
