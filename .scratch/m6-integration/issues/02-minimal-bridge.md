# 02: 最小版橋接程式（Gazebo 深度 → TCP）

Status: ready-for-human
Closed: 2026-12-23
Category: enhancement

**為什麼：** 橋接程式由別的組員負責（2026-12-10），但 Gazebo 組的 repo（`rescue-drone-sim`，2026-12-22 版）裡還沒有，深度接不到開發板程式。使用者 2026-12-23 決定先寫一個最小版，不用等對方。

**What to build:** PC 上的程式 `src/bridge`：訂閱 Gazebo 的深度 topic，用 `src/downsample` 縮成 160×120，照 spec §4 的 TCP 格式送給開發板。

**不包含：** 姿態和位置（PX4 直接用 MAVLink 送）、RGB 串流、改 Gazebo 組的場景或飛行高度。

## 驗收條件

- [x] 訂閱 `/depth_camera`（可以用命令列換），只收 R_FLOAT32；格式、長度、縮小倍數不對時報錯結束
- [x] `timestamp` 是影像標頭的 sim time（毫秒），`frame_id` 每幀遞增
- [x] TCP server 照 §4：只服務最新的連線、只留最新一幀、`TCP_NODELAY`（跟回放程式共用 `src/program/frame_server.h`）
- [x] 平常的 preset 不需要 Gazebo 也能編（`DEV_BOARD_BRIDGE` 預設關）
- [x] 用九宮格場景實跑：`agl` 正確、推薦和確認有結果、暫停 Gazebo 後自動恢復
- [ ] 接真的 PX4 SITL（留到 M6 聯調，manual-tests 3.x，不擋這張）
- [x] 人審過（F-2）

## Comments

### 2026-12-23：實測

`rescue-gz` 容器跑 `rescue_lesson3`＋靜止的 `x500_rescue`，開發板程式和假 server 在主機上。沒有 PX4，姿態用臨時腳本照 Gazebo 的 sim time 送（水平、yaw 90°、速度 0）。

| 相機離地 | 結果 |
| --- | --- |
| 7.5 m | 10 FPS，`agl` 7.500；推薦正下方（跟 `docs/demo/gazebo` 的結果一樣）；「換一個」有新的點；確認回 `too_high` |
| 4 m | `agl` 4.000；推薦正下方；確認合格；「換一個」回 `excluded`（視野小，全部在排除半徑 2 m 內） |

- 暫停 Gazebo：heartbeat 變 `no_depth`，3 秒後開發板重連；繼續後自動恢復 `ok`，只剩一條連線（manual-tests 3.14）
- 沒驗到的：無人機移動和傾斜、真的 PX4 時間戳（P1）、雜訊、`ogre` 算圖引擎（這次是 `ogre2`，Gazebo 組的指令用 `ogre`）、H1V1 經過區網
- socket 的部分沒有單元測試（E-4 測試不連網），降採樣和 TCP 編碼是既有測試涵蓋的函式

### 2026-12-23：關閉

Merged in https://github.com/i0cRAY/dev_board/pull/25. 使用者審過 `to_depth_frame` 和 `frame_server.h`。接真的 PX4 SITL 還沒做，留到 M6 聯調。
