# 01: 在這台電腦接上真的 PX4 SITL（自己編譯 PX4＋Gazebo Jetty）

Status: ready-for-agent
Category: enhancement

**為什麼：** M6 02 的橋接程式只接過 Gazebo，姿態是臨時腳本送的。時間零點（P1）、地標座標誤差、移動中確認（manual-tests 3.x）都要有真的 PX4 才能測，所以 M3 先把這段接通。

**What to build:** 在 `rescue-gz`（Gazebo Jetty）上編譯 PX4 SITL 的 Docker image，加上啟動腳本和說明。無人機在九宮格場景懸停時，開發板程式同時收到橋接程式的深度和 PX4 的 MAVLink，推薦和確認都有結果。

**做法（2026-12-25 使用者決定）：** 自己編譯 PX4，不用官方的 `px4io/px4-sitl-gazebo`。官方 image 是 Gazebo Harmonic，Gazebo 組用的是 PX4 main＋Jetty，查證結果要在接近他們的環境測才有參考價值。

## 已查到的事

- PX4 main（`8fe762a`，2026-12-24）的 `gz_bridge` 和 `gz_plugins` 會找 gz-transport 15、gz-sim 10，也就是 Jetty。只讀過 CMake，還沒編過
- 環境變數 `GZ_DISTRO` 是 `harmonic` 時只找 Harmonic 的套件，不能設成這個值
- PX4 的 `Tools/setup/ubuntu.sh` 會裝 `gz-harmonic`，要加 `--no-sim-tools`，不然會跟 Jetty 混在一起。這個選項也會略過同一段的其他模擬套件（`bc`、`cppzmq-dev`、`libeigen3-dev`、`libopencv-dev`、`protobuf-compiler`、GStreamer 等），缺的要自己裝
- Gazebo 組的 `install.sh` 把模型和場景複製進 PX4 的 `Tools/simulation/gz/`，用 `PX4_DIR` 指定 PX4 的位置
- 他們的啟動指令（把機型和場景換成這張要用的）：

  ```bash
  HEADLESS=1 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500_rescue PX4_GZ_WORLD=rescue_lesson3 PX4_GZ_SIM_RENDER_ENGINE=ogre ./build/px4_sitl_default/bin/px4
  ```

- 沒接地面站時，第一次要在 `pxh>` 下 `param set NAV_DLL_ACT 0`；起飛用 `param set MIS_TAKEOFF_ALT <高度>` 和 `commander takeoff`
- 給開發板的 MAVLink（spec §4，程式在 PC 上跑）：

  ```
  mavlink start -u 14581 -o 14541 -t 127.0.0.1 -m onboard -r 4000000
  ```

- PX4 的 north 是 Gazebo 世界 +Y，east 是世界 +X（Gazebo 組的 README）

## 驗收條件

### 環境

- [ ] 新的 Dockerfile 以 `rescue-gz` 為底，編出 `px4_sitl_default`；CMake 找到的是 gz-transport 15，image 裡沒有裝 Harmonic
- [ ] PX4 和 `rescue-drone-sim` 都固定 commit，版本寫在 Dockerfile。`rescue-drone-sim` 用 `5564a3a`，現有的 `rescue-gz` 裡是舊的 `1399dc2`；PX4 先問 Gazebo 組用哪個 commit，沒回就用 `8fe762a`
- [ ] 不改 Gazebo 組的模型和場景，不改 PX4 原始碼。非改不可時先停下來，把原因寫在 Comments
- [ ] 啟動腳本一次開好 PX4、Gazebo 和給開發板的 MAVLink instance；結束後沒有留下 PX4 或 Gazebo 的程序
- [ ] README 或 `docs/manual-tests.md` 的 M3 準備寫上建置、啟動、起飛的指令

### 接通（九宮格 `rescue_lesson3`、`x500_rescue`，開發板程式和假 server 在主機上）

- [ ] 起飛後懸停，heartbeat 是 `ok`；記下深度 FPS 和 `ATTITUDE`、`LOCAL_POSITION_NED` 的實際頻率，spec §4 要求 ≥ 30 Hz
- [ ] 記下深度幀 `timestamp` 和 MAVLink `time_boot_ms` 的差（manual-tests 3.2），結果寫到 `discussion.md` P1。差很多時不要自己加換算，先問（B-2）
- [ ] 相機離地約 4 m、7.5 m 各懸停一次：記下 `agl` 和 Gazebo 真值的差
- [ ] 兩個高度各按一次「推薦」和「確認」，都有回結果；7.5 m 的確認是 `too_high`。4 m 的結果照實記，不合格時寫出原因
- [ ] 用錄檔（`--record`）留下一次完整流程，離線回放的結果跟當時一樣
- [ ] 結果和 commit 記到 `docs/manual-tests.md` 的紀錄表

### 育樂街（`tainan_quake_yule`、`x500_rescue`，九宮格接通後再做）

- [ ] 啟動腳本可以選場景，不用改檔案
- [ ] 從起降點 H 飛到投放點 D14 正上方：世界座標 (−43, 45)，也就是 PX4 north 45、east −43。巡航高度 30 m，到了再垂直下降，避開建築和電線
- [ ] 相機離地約 4.5 m 懸停按「確認」，預期合格（2026-12-23 靜止測試時 19 個投放點都合格）；不合格時照實記下原因，不改門檻
- [ ] 記下懸停時的水平誤差（Gazebo 真值跟 D14 的距離）和深度 FPS，場景比九宮格大，要看 FPS 有沒有掉
- [ ] 錄檔，結果記到 `docs/manual-tests.md` 的紀錄表

飛過去用一支小的測試腳本（MAVSDK，參考 Gazebo 組的 `scripts/quake_drop_mission.py`），只用來測試，不連結進開發板程式。Gazebo 組的腳本不能直接用：它下降到 12 m 就投放，超過我們的 `drop_max_height` 5 m，會回 `too_high`。

## 不包含

- manual-tests 其他的 3.x：z-depth、雜訊、相機方向、地標誤差、建築、移動中確認、重置和暫停。接通後另外開 ticket
- 育樂街其他 18 個投放點，和 `x500_rescue_grip`（相機往前 0.15 m，`t_cam` 要跟著改）
- 相機位置 `t_cam`（G2b）：設定檔是 0，但 `x500_rescue` 的相機在機身下方 0.15 m。要在測地標誤差之前處理，這張不改
- H1V1、RGB 串流、投放機構、真的 C++ server
- 改判斷核心的規則或參數

## 風險

- Gazebo 組在 Ubuntu 26.04 編譯，`rescue-gz` 是 24.04，不保證一次編得過。編不過時把錯誤記在 Comments，再決定要不要換底
- Gazebo 組用 `ogre` 算圖，M6 02 測的是 `ogre2`。先用 `ogre`；在容器裡跑不起來才換 `ogre2`，並記下來
- 這台電腦記憶體 15 GB，編譯時要限制平行數，以免記憶體不夠

## Comments

### 2026-12-25：開 ticket

- 使用者選「在 `rescue-gz` 裡自己編譯 PX4」（做法 1）。

### 2026-12-26：加上育樂街 D14

- 使用者決定加進這張：九宮格先接通，再換育樂街飛到 D14 按「確認」。D14 是離起降點最近的投放點（約 62 m）。
- 使用者確認：demo 用育樂街；投放高度可以從 12 m 改成 4～5 m。Gazebo 組的 `5564a3a` 還是 12 m，等他們的腳本和 `quake_drop_zones.csv` 更新；這張用自己的測試腳本，不受影響。
