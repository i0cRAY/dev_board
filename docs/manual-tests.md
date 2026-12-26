# 手動測試清單

自動測試（`ctest`，見 README）只測判斷核心和通訊的純邏輯（`src/link`），用的是合成深度。socket、Gazebo、板子、XR 要人跑一次、用眼睛看，就照這份清單。預期結果都以 `dev_board_spec.md` §14 為準，這裡只寫怎麼跑、看哪裡、怎樣算過。

- 每個里程碑做完時跑它那一節；M6 再把全部跑一次
- 每跑一項，在下面的紀錄表寫日期、版本（`git rev-parse --short HEAD`）、結果；不過的寫看到什麼
- 橋接程式由別的組員寫（2026-12-10），指令等對方給了再補

## 共通：每次開始前

- [ ] `git status` 乾淨，記下 commit
- [ ] `ctest --preset pc-debug` 全過
- [ ] 確認 `config/dev_board.json` 的連線（IP、port）和這次的環境一致
- [ ] 打開回放紀錄：開發板程式加 `--record <檔案>`（PC 上才開，H1V1 的 rootfs 是 ramdisk 不要錄），每項測試都留一份，出問題可以離線回放（M2 一節的「錄檔和回放」）

## M2 通訊：回放程式＋假 server（PC）

**準備**：一個終端機跑開發板程式，一個跑回放程式，一個跑假 server。回放內容先用合成深度：平地離地 3 m 和 7.5 m。先編譯（README），從專案根目錄執行，Ctrl-C 結束：

- 假 server（先開）：收的 port 是設定檔的 `network.server_port`。每則訊息印一行，前面是啟動後幾秒；同樣的內容（不含時間）寫進第二個參數的檔案。`height` 在螢幕上每秒只印一行摘要（這 1 秒收到幾則、幾則 `agl` 沒有值、最後一則的 `agl`），檔案照樣每則一行（M2 04 O1）。在終端機打指令（一行一個）送請求到 `network.board_host`、`command_port`：`suggest`（推薦）、`next`（換一個）、`check`（確認）；送出的請求印 `sent …`，只印不寫檔。收到結果會自動回 ack

  ```bash
  build/pc-debug/fake_server config/dev_board.json fake_server.log
  ```

- 回放程式：當 TCP server，綁設定檔的 `network.depth_port`，送合成深度；同時代替 PX4 用 UDP 送 MAVLink 到 `network.board_host`、`mavlink_port`：`ATTITUDE` 100 Hz、`LOCAL_POSITION_NED` 30 Hz，`time_boot_ms` 跟深度幀的 sim time 同一個零點。印出連上、斷線、關掉舊連線。選項（都可以不給）：
  - `--scene <名字>`：場景，預設 `flat-3m`。名字寫錯會印可用的名字。`flat-3m`、`flat-7.5m`（平地離地 3 m、7.5 m）；`zone-2x2-invalid`、`zone-row-invalid`、`zone-4-cells-invalid`、`zone-all-invalid`（3 m 平地，Z 內 2×2 格、一整排 4 格延伸到外圈外、4 個分開的格、整片 Z 的深度像素改成 0，2.15～2.18）；`check-8ok-2hole`、`check-7ok-3hole`、`check-4ok-3hole-3slope`（3 m，每 10 幀一個循環：8 幀平地＋2 幀 `hole`、7＋3、4＋3 `hole`＋3 `slope`，2.19～2.21；循環的 10 幀不管確認從哪一幀開始收，各種幀的數量都一樣。前提是開發板收到連續的 10 幀：FPS 開很高或板子太慢而丟幀時數量會變，用預設的 30 FPS）
  - `--fps <1～1000>`：深度的 FPS，預設 30（2.11 用 5）。MAVLink 頻率不變
  - `--mavlink-offset-ms <毫秒>`：MAVLink 的 `time_boot_ms` 加上這個偏移，可以是負的（2.9 用 2000）。負的偏移在最前面幾秒算出來是負數，那幾秒不送 MAVLink
  - 執行中按鍵（不用按 Enter，stdin 是終端機時；從管線讀也行）：`d` 停掉／恢復深度，`m` 停掉／恢復 MAVLink，每次印一行。停掉時連線和計時照舊，只是不送；恢復後 sim time、`time_boot_ms` 是現在的時間，所以開發板看到的是一段空白。停掉深度超過 3 秒開發板會因為 `recv` 逾時重連（§4），連線自己恢復

  ```bash
  build/pc-debug/replay config/dev_board.json --scene flat-7.5m
  ```

- 開發板程式：送到設定檔的 `network.server_host`、`server_port`，綁 `network.command_port` 收 server 的請求，啟動時印出這次的 `session_id`；主動連 `network.depth_host`、`depth_port` 收深度，連不上或斷線時每 1 秒重連，印出連上和斷線的原因；綁 `network.mavlink_port`（預設 14541，14540 是 server 在用）收 MAVLink，只收不送

  ```bash
  build/pc-debug/dev_board config/dev_board.json
  ```

- 錄檔和回放（M2 08）：開發板程式加 `--record <檔案>`，把交給開發板端 `link` 的每個輸入（TCP 收到的位元組、MAVLink、server 的 datagram、時間前進、斷線和重連）連同本機時間寫進檔案（二進位，一秒約 1 MB，格式見 `src/link/recording.h`）。檔頭記這次的 `session_id` 和設定檔 `camera.depth` 的寬高；回放要用錄的時候同一份設定檔（寬高不同會報錯，門檻不同檢查不到）。檔案已經存在時拒絕錄（不會蓋掉），要重錄先自己刪掉

  ```bash
  build/pc-debug/dev_board config/dev_board.json --record rec.bin
  ```

  離線回放：不開 socket，照錄檔裡的本機時間把輸入依序餵給開發板端 `link`，把它要送的 datagram 解碼後一行一行印出來，格式跟假 server 寫的檔案一樣（`session_id` 也是錄的那一次的），同一份錄檔每次印的都一樣

  ```bash
  build/pc-debug/dev_board config/dev_board.json --replay-offline rec.bin
  ```

  走網路播回去：回放程式等開發板連上，照錄檔裡的相對時間送 TCP 位元組（一幀一幀）和 MAVLink；server 的 datagram 不送，要的話在假 server 重按。播完印一行就結束

  ```bash
  build/pc-debug/replay config/dev_board.json --play rec.bin
  ```

### 基本流程

| # | 步驟 | 看什麼 | 通過 |
| - | ---- | ------ | ---- |
| 2.1 | 只開開發板程式 | 假 server 收到的 heartbeat | 1 Hz；`state` = `no_depth`，`timestamp` = `null` |
| 2.2 | 開回放程式（3 m 平地） | heartbeat、`height` | `state` = `ok`；`height` ≥ 10 Hz、`agl` ≈ 3.0 |
| 2.3 | 回放 7.5 m（`--scene flat-7.5m`），假 server 送「推薦」 | 推薦結果 | 找得到；有 `ack` |
| 2.4 | 接著送「換一個」 | 第二個點 | 離第一個點 ≥ 排除半徑 |
| 2.5 | 回放 3 m（`--scene flat-3m`，預設），送「確認」 | 確認結果 | 合格（`ok=true`） |

### 異常（M1 測過規則，這裡走網路複驗）

| # | 步驟 | 通過 |
| - | ---- | ---- |
| 2.6 | 只送深度、不送 MAVLink（回放程式開著，按 `m` 停掉 MAVLink，等 2 秒），按「推薦」和「確認」 | 都回 `no_px4` |
| 2.7 | 回放中途停掉深度（按 `d`，等 1 秒），按「推薦」；再按 `d` 恢復，heartbeat 回到 `ok` | 回 `no_depth`，不會用舊資料回 `ok=true` |
| 2.8 | 回放中途停掉 MAVLink（按 `m`，等 1.5 秒），按「推薦」；再按 `m` 恢復後再按一次，要找得到 | 回 `no_px4`，不會一直等 |
| 2.9 | MAVLink 的時間故意加 2 秒（`replay config/dev_board.json --mavlink-offset-ms 2000`） | 回 `no_px4` |
| 2.10 | 確認收幀途中再送一次（`request_id` 較大） | 只回新的那個 |
| 2.11 | 深度降到 5 FPS（`--fps 5`），按「確認」 | 回 `no_depth` |

### 異常（這裡第一次測）

| # | 步驟 | 通過 |
| - | ---- | ---- |
| 2.12 | 假 server 讓確認 15 掉包，送 16，再讓 15 的重送到 | 只回 16 的結果 |
| 2.13 | 重啟假 server（`seq`、`request_id` 從頭開始） | 訊息不會被當成重複丟掉 |
| 2.14 | 重啟開發板程式 | 同上；回放程式自動重連，只剩一條連線 |
| 2.14a | 開發板先開（沒有深度來源），再開 `camera.depth` 尺寸不同的回放程式 | `cannot reach …` 和 `lost …: corrupt frame header: got …, camera.depth is …`（兩邊尺寸）各印一次，每秒重連不重印（M2 03 O1） |
| 2.14b | `depth_host` 設成同網段沒開機的位址 | `connect timed out`、`No route to host` 各印一次，不輪流洗版 |
| 2.14c | 每次連上就送數值不同的亂碼、或把錯亂的表頭分兩次送 | `corrupt frame header` 只印一次，不會每秒交替印 `connected` 和 `lost` |
| 2.14d | 上面任一種之後換正常回放程式，再停掉 | 切出第一幀時印一次 `connected`；停掉後 `lost`／`cannot reach` 照印 |

### 回放程式的命令列和終端機（M2 07，改到 `src/replay/main.cpp` 時要重跑，沒有自動測試）

| # | 步驟 | 通過 |
| - | ---- | ---- |
| 2.27 | 回放程式給錯的選項：`--scene nope`、`--fps 0`、`--fps 1001`、`--mavlink-offset-ms abc`、`--fps`（沒給值）、`7.5`（M2 05 的位置參數）、`--play x --fps 5` | 都印一行說哪個選項錯在哪（`7.5` 是 `'7.5' is not an option`）、再印用法和場景清單，結束碼 2，不會啟動 |
| 2.28 | 在終端機前景執行回放程式，按 `d`、`m`、`x`、`d`（不按 Enter），Ctrl-C | 每個 `d`、`m` 印一行（`depth stopped`、`MAVLink stopped`、`depth resumed`），`x` 不理、按鍵不回顯；結束後 `stty -a` 是 `icanon`、`echo` |
| 2.29 | 在互動 shell 用 `&` 背景執行回放程式，在 shell 打字按 Enter，`jobs`；再 `fg`，按 `d`，Ctrl-C | `jobs` 是執行中，不是 `suspended (tty input)`；打的字進 shell；`fg` 之後 `d` 有反應；結束後終端機還原 |
| 2.30 | 前景執行、Ctrl-Z、`bg`、`kill -TERM %1`（bash 和 zsh 各做一次） | 程式結束（`jobs` 空的），不是停住；shell 的提示列沒被蓋掉：打幾個字再按方向鍵左，行編輯正常（不會印出 `^[[D`） |
| 2.32 | 前景執行、Ctrl-Z、`fg`，按 `d`（不按 Enter），Ctrl-C | `fg` 之後 `d` 馬上印 `depth stopped`、不回顯；結束後 `stty -a` 是 `icanon`、`echo` |
| 2.31 | `printf 'dmd\n' \| build/pc-debug/replay config/dev_board.json`（stdin 是管線） | 依序印 `depth stopped`、`MAVLink stopped`、`depth resumed`；管線關了之後程式照常跑 |

### 錄檔和回放

| # | 步驟 | 通過 |
| - | ---- | ---- |
| 2.22 | 開發板程式加 `--record rec.bin`（`rec.bin` 已經有的話先刪掉），回放 3 m 平地，假 server 按「推薦」、「確認」各一次，Ctrl-C 結束三支程式。再 `--replay-offline rec.bin` 兩次，輸出各存成檔案 | 兩次輸出完全一樣；跟假 server 的 log 檔逐行相同（`diff` 沒有差別） |
| 2.23 | 開新的假 server、開發板程式（不加 `--record`），回放程式 `--play rec.bin` | 播完印 `recording finished`；假 server 的 `height` 的 `agl` 都是 3.000，heartbeat `state=ok`、`fps` 約 30 |
| 2.24 | 錄檔用 `head -c` 剪掉尾巴，離線回放和 `--play` | 都印「最後一個輸入不完整」的警告，前面的照回放；不是錄檔的檔案（例如假 server 的 log）回報 `not a recording`、結束碼 1 |
| 2.25 | `--record` 指到已經存在的檔案；離線回放和 `--play` 用 `camera.depth` 尺寸不同的設定檔（複製一份改寬高） | 前者印 `refusing to overwrite`、結束碼 1、原檔不變；後者印 `recording was made with camera.depth 160x120, the config has …`、結束碼 1 |
| 2.26 | `--play` 播一份錄到錯亂表頭的錄檔（用 M2 03 的亂碼來源錄的，或手寫一個） | `--play` 印 `corrupt frame header … skipping until the recorded reconnect`，不把錯亂的位元組送上網（要看開發板怎麼處理錯亂表頭用離線回放） |

### 回放場景（複驗）

| # | 步驟 | 通過 |
| - | ---- | ---- |
| 2.15 | `--scene zone-2x2-invalid`：Z 內 2×2 格像素改成 0，按「確認」 | `hole` |
| 2.16 | `--scene zone-row-invalid`：Z 內一整排 4 格、延伸到外圈外改成 0，按「確認」 | `hole` |
| 2.17 | `--scene zone-4-cells-invalid`：Z 內 4 個分開的格改成 0，按「確認」 | `invalid_depth` |
| 2.18 | `--scene zone-all-invalid`：整片 Z 改成 0，按「確認」 | `invalid_depth` |
| 2.19 | `--scene check-8ok-2hole`：確認的 10 幀 8 合格＋2 `hole`，按「確認」 | `ok=true` |
| 2.20 | `--scene check-7ok-3hole`：7 合格＋3 `hole`，按「確認」 | `ok=false`、`hole` |
| 2.21 | `--scene check-4ok-3hole-3slope`：4 合格＋3 `hole`＋3 `slope`，按「確認」 | `ok=false`、`hole`（平手） |

## M3 橋接＋Gazebo（接真的 PX4 SITL）

2026-12-14 曾經併進 M6，2026-12-25 恢復 M3，編號不變。

**準備**：Gazebo＋PX4 SITL 跑起來；橋接程式（`src/bridge` 最小版，或組員的）連到開發板程式；開發板程式在自己的電腦或 Gazebo 那台都可以。每個場景都錄下深度和姿態。在自己的電腦跑：`sim/start.sh`、`sim/fly.sh`（README「PX4 SITL＋Gazebo」一節）。

### 先查證（結果記到 discussion.md 對應的編號）

| # | 步驟 | 看什麼 | 通過 |
| - | ---- | ---- | ---- |
| 3.1 | 平地懸停 3 m，存一幀原始深度 | 畫面中央和邊角的深度 | 邊角跟中央差不多 = z-depth；邊角明顯較大 = 射線距離（G1） |
| 3.2 | 同一時間比深度幀的 `timestamp_ms` 和 MAVLink `time_boot_ms` | 兩者差多少 | 幾乎一樣 = 同一個零點；差很多 = 零點不同，要換算（P1） |
| 3.3 | 平地懸停，連存 30 幀 | 同一個像素的深度跳動 | 有跳動 = 雜訊有作用（G7）；記下降採樣後的 stddev |
| 3.4 | 機頭朝北，在機身前方放一個箱子 | 箱子出現在深度圖的哪一邊 | 方向跟 spec §5 的座標轉換一致（G3） |
| 3.5 | 讀 Gazebo 模型檔 | 相機、投放機構相對機身的位置；相機內參、hfov | 跟 `config/dev_board.json` 一致（G2a～G2c、G4） |

### 完成的標準

| # | 步驟 | 通過 |
| - | ---- | ---- |
| 3.6 | 平地懸停 1.5／3／4／7.5／12／18／25 m，看 `height` | `agl` 接近 Gazebo 真值（記下誤差）；25 m `agl` = `null`；程式不當掉 |
| 3.7 | 同上，各高度按「確認」（3、4 m 時 pitch 4°） | 1.5 m `too_low`；3 m（pitch 4°）`too_low`；4 m 合格；7.5 m `too_high`；12、18 m `too_high`；25 m `invalid_depth` |
| 3.8 | 10 m 建築：屋頂中央、Z 離屋頂邊 0.25 m 和 0.45 m、地面離牆 0.25 m、遠處地面，各按「確認」 | 合格；`hole`；`hole`；`hole`；合格 |
| 3.9 | 平地 4 m，1 m/s 等速飛行中按「確認」；停穩再按 | `moving`；合格 |
| 3.10 | 已知世界座標的地標，機頭朝北、東、南、西各推薦一次 | `north`、`east` 跟真值差 < 0.15 m |
| 3.11 | 同一地標，1 m/s 飛過時推薦 | 跟機頭朝北懸停差 < 0.15 m |
| 3.12 | `t_cam` 改成往右 0.15 m（相機模型也一起移），重做 3.10 | 同上；再投影回去落在同一個像素 |
| 3.13 | 確認判 `hole` 後重置 Gazebo，按「推薦」 | 不會回 `excluded` |
| 3.14 | 暫停 Gazebo 10 秒再繼續 | 最慢約 1.5 秒後 heartbeat 變 `no_depth`；繼續後自動恢復，橋接程式只剩一條連線 |

## M5 上板（H1V1）

**注意**：SD 卡根目錄只放 `FW98690T.BIN`；不寫 eMMC、不放 `FW98690A.BIN`／`LD98690A.BIN`。放程式的方式等助教回覆（discussion.md B1、B3～B5）。

### 第一天：只求打通

| # | 步驟 | 通過 |
| - | ---- | ---- |
| 5.1 | 開機，telnet 登入 `192.168.0.3` | 登得進去 |
| 5.2 | PC 和板子在同一個區網，互 ping | 通 |
| 5.3 | `cmake --build --preset h1v1`，把 `dev_board` 和 `dev_board_tests` 放上板子 | 測試在板子上全過；`dev_board` 跑得起來 |
| 5.4 | PC 跑回放程式和假 server，指向板子 | TCP 深度、MAVLink、UDP 各自收得到（看 heartbeat 變 `ok`） |
| 5.5 | 改接 Gazebo 的橋接程式和 PX4 | 同上 |

### 接著

server 也跑在 H1V1 上（2026-12-21）：5.7～5.10 要把 server 一起開在板子上量，結果才算數。

| # | 步驟 | 通過 |
| - | ---- | ---- |
| 5.6 | 同一份錄檔，PC 和板子各回放一次，存下判斷結果 | 兩份結果一樣 |
| 5.7 | 7.5 m 平地按「推薦」20 次，記每次耗時 | 都 ≤ 1 秒；超過 200 ms 就排優化 |
| 5.8 | 看 `height` 的送出頻率 | ≥ 10 Hz |
| 5.9 | 4 m 平地按「確認」20 次 | 約 1.5 秒內回 |
| 5.10 | 跑的時候看 `top` | 記下 CPU、記憶體（板子 Linux 只有 384 MB） |
| 5.11 | 拔板子網路線 10 秒再插回 | 自動恢復；橋接程式只剩一條連線 |
| 5.12 | 暫停 Gazebo 10 秒再繼續 | 同 3.14 |

## M6 聯調驗收（接 server、XR）

| # | 步驟 | 通過 |
| - | ---- | ---- |
| 6.1 | XR 上按推薦、換一個、確認，看高度和 heartbeat | 流程跑得完，XR 顯示的值跟開發板送的一致 |
| 6.2 | 推薦後等 `ok` 過期 | XR 清掉合格提示 |
| 6.3 | 確認回 `hole`、`moving`、`too_high` | XR 顯示對應的文字和提示 |
| 6.4 | 拔板子網路線 10 秒 | XR 約 3 秒後顯示「開發板離線」；插回後恢復 |
| 6.5 | 推薦一個地標後，機身移到別處、7.5 m 降到 3 m、機頭轉 90°，懸停看 XR 的框 | 框仍在地標上（差 < 0.2 m），大小跟距離一致 |
| 6.6 | 把 §14 整張表跑一次 | 達到 §14 的通過標準（全組同意後的數字） |

## 紀錄

| 日期 | commit | 項目 | 結果 | 備註 |
| ---- | ------ | ---- | ---- | ---- |
| 2026-12-07 | fe7ce8f | 2.1 | 通過 | Claude 跑（pc-debug）：假 server 每 1.000 s 收到一則，`state=no_depth`、`timestamp=null`、`fps=0`，`seq` 0～3 遞增；檔案內容跟螢幕一樣（不含時間） |
| 2026-12-07 | 6e18d5a | 2.1 | 通過 | Claude 跑（pc-debug），review 修正後重跑：每 1.000 s 一則，`state=no_depth`、`timestamp=null`、`fps=0`，`seq` 0～3；檔案跟螢幕一致 |
| 2026-12-08 | e03c0d1 | M2 03 重連 | 通過 | Claude 跑（pc-debug），2.14 的「回放程式自動重連，只剩一條連線」部分（`seq`、`request_id` 的部分等 M2 06）：假 server 收到 heartbeat `state=no_px4`、`fps` 30（偶爾 31），`timestamp` 是幀的 sim time；SIGTERM 回放程式 → 開發板印 `closed by peer`，回放程式重開後自動連上；SIGTERM、`kill -9` 開發板再重開 → 回放程式只剩一條連線（`ss` 數 1）；另一個用戶端連進來 → 回放程式關掉舊連線，開發板重連；SIGSTOP 回放程式 4.5 秒 → 開發板印 `no data for 3000 ms` 後重連 |
| 2026-12-08 | b317029 | 2.14a～2.14d | 通過 | Claude 和 QA 跑（pc-debug＋sanitizer）：2.14a 印 refused、corrupt（320x240 vs 160x120）各一行；2.14b 用 172.17.0.250，15 秒兩行；2.14c 亂碼來源 10 秒、分段表頭 9 秒都只印 `connected`、`lost` 各一次；2.14d `connected` 一次、heartbeat `no_px4 fps=30`，停掉後 `closed by peer`、refused 照印；SIGSTOP 7 秒 `no data for 3000 ms` 一次。印訊息的規則沒有自動化測試（A-1、E-4，M2 03 決定），改到 `src/dev_board/depth_connection.cpp` 時要重跑 |
| 2026-12-08 | 5ae8213 | 2.2 | 通過 | Claude 跑（pc-debug＋sanitizer），回放 6 秒：開發板印 `MAVLink on UDP port 14541`；回放程式連上後假 server 收到 heartbeat `state=ok`、`fps=30`，`timestamp` 是回放的 sim time；height 摘要每秒 30～31 則、`agl null x0`、`last agl=3.000`，檔案裡 151 則 `agl=3.000`；停掉回放程式後回到 `no_depth`、height 每秒約 20 則 `agl=null`（每 50 ms 一則）。三支程式 SIGTERM 都 exit 0 |
| 2026-12-08 | 7e81dbb | 2.3～2.5 | 通過 | Claude 跑（pc-debug＋sanitizer），假 server 從 FIFO 讀指令：回放 7.5 m，`suggest` → `ack ack_type=suggest_request`、`drop_suggestion ok=true pixel_u=320 pixel_v=240 forward_m=0.000 right_m=0.000 depth_m=7.500`，`request_session_id` 是假 server 的；`next` → 第二點 `forward_m=-2.250 right_m=0.000`，離第一點 2.25 m；換回放 3 m，`check` → `ack ack_type=check_request` 同一毫秒，0.32 s 後 `drop_check ok=true reason=null`。推薦的 ack 在 pc-debug 晚 260 ms 才到（ack 和結果在核心算完推薦後一起送），pc-release 是 6～10 ms |
| 2026-12-08 | 361e8f8 | 2.3～2.5 | 通過 | Claude 跑（pc-debug＋sanitizer），review 修正後重跑（ack 不等推薦算完、結果帶核心接受的請求的 session）：回放 7.5 m，`suggest` 送出後 12 ms 收到 `ack ack_type=suggest_request`，再 232 ms 收到 `drop_suggestion ok=true pixel_u=320 pixel_v=240 forward_m=0.000 right_m=0.000 depth_m=7.500`；`next` 10 ms 收到 ack，第二點 `pixel_v=341 forward_m=-2.250 right_m=0.000`，離第一點 2.25 m（排除半徑 2.0）；換回放 3 m，`check` 14 ms 收到 `ack ack_type=check_request`，0.33 s 後 `drop_check ok=true reason=null`。三個結果的 `request_session_id` 都是假 server 的 session_id。四支程式 SIGTERM 都 exit 0 |
| 2026-12-09 | b6e1ced | 2.12～2.14 | 通過 | Claude 跑（pc-debug＋sanitizer），回放 3 m，假 server 從 FIFO 讀指令。2.12：`drop`、`check`（request_id 0 不送）、`delay 500`，350 ms 後 `check`（request_id 1）→ 0 的 300 ms 重送晚 500 ms 到；只收到 1 的結果（`drop_check request_id=1 ok=true`，送出 0.33 s 後），0 的 `ack` 在 0.36 s 後才到，沒有 0 的結果。2.13：`restart`（新 session_id，request_id 從 0）→ `check` 0、`suggest` 1 都有結果，`request_session_id` 是新的，沒被當成重複；殺掉假 server 重開（log 另開）→ 開發板沒重啟，heartbeat `seq` 743 接著收，`check` 0 有結果。2.14：殺掉開發板重開 → heartbeat 新 `session_id`、`seq` 從 1 起都收到（`discarded` 0 則），`check` 1 有結果；回放程式印 `disconnected`、`connected`，`ss` 數到 1 條連線。收幀途中重啟 server 是已知限制（§12），這次沒測 |
| 2026-12-09 | 590f682 | 2.22～2.26 | 通過 | Claude 跑（pc-debug＋sanitizer），QA 子代理獨立再跑一次：2.22 錄 3 m 平地（推薦、確認各一次），`--replay-offline` 兩次輸出相同，跟假 server 的 log 逐行相同（301／125 行，`diff` 無差別）；2.23 `--play` 播回去 256 幀、1167 則 MAVLink，`agl` 都是 3.000，heartbeat `state=ok`、`fps` 29～31，Ctrl-C 印 `recording stopped`；2.24 剪尾巴的錄檔、非錄檔、不存在的檔都符合；2.25 `--record` 指到已存在的檔案印 `refusing to overwrite`、結束碼 1、原檔不變，`camera.depth` 尺寸不同（160x120 的錄檔配 80x60 的設定檔）兩種模式都印 `recording was made with camera.depth 160x120, the config has 80x60` 結束碼 1；2.26 手寫的 v2 錄檔（好幀、壞表頭、重連、好幀）`--play` 印 `corrupt frame header … skipping until the recorded reconnect`，用 TCP 客戶端收到的正好是好幀、沒有壞位元組。錄檔格式版本 2，讀到版本 1 或 3 報版本不對 |
| 2026-12-09 | 3e2de42 | 2.6～2.11、2.15～2.21、2.27～2.32 | 通過 | Claude 跑（pc-debug＋sanitizer），QA 子代理獨立跑過兩輪（a5e196e、a64da5f、aa1b1ba）。2.6 按 `m` 停 MAVLink 後推薦、確認都 `no_px4`；2.7 按 `d` 後推薦 `no_depth`、再按 `d` heartbeat 回 `ok fps=30`（停超過 3 秒開發板印 `no data for 3000 ms` 重連）；2.8 停 MAVLink 推薦 `no_px4`，恢復後推薦 `ok=true`；2.9 `--mavlink-offset-ms 2000` 推薦 `no_px4`；2.10 相隔 0.15 秒送兩次確認，兩個都有 ack，只有 request_id=1 有結果；2.11 `--fps 5` 確認 `no_depth`、heartbeat `fps=5`。2.15～2.21（HEAD，各一次，QA 各 3～4 次相同）：`zone-2x2-invalid` `hole`（`hole:10`）、`zone-row-invalid` `hole`、`zone-4-cells-invalid` `invalid_depth`、`zone-all-invalid` `invalid_depth`、`check-8ok-2hole` `ok=true`、`check-7ok-3hole` `ok=false reason=hole counts={hole:3}`、`check-4ok-3hole-3slope` `hole`（`hole:3,slope:3`，平手取 hole）。2.27～2.32：錯的選項各印一行訊息和用法、結束碼 2；終端機單鍵不用 Enter、結束後還原；背景 `&` 不被 SIGTTIN 停掉、`fg` 後有反應；前景 Ctrl-Z、`bg`、`kill -TERM` 結束且 bash 的 readline 提示列不被蓋掉；Ctrl-Z、`fg` 後單鍵模式回來；管線 `printf 'dmd\n'` 正常。2.16 在網路上跟 2.15 一樣是 `hole:10`，分不出新的整排 4 格（用逐像素的單元測試分）。2.4 的第二個點離第一個點 2.25 m（排除半徑 2.0） |
| 2026-12-09 | 5628dc4 | 2.1～2.32 全部（M2 09 驗收） | 通過 | Claude 在同一個 commit（`git status` 乾淨）、pc-debug＋sanitizer 一次跑完：`ctest --preset pc-debug` 全過（196 秒）後，用腳本開假 server、開發板、回放程式，指令從 stdin 送；2.27～2.32 用 tmux 的 bash 和 zsh。**2.1** 只開開發板：heartbeat 每 1.000 s 一則，`state=no_depth`、`timestamp=null`、`fps=0`，height 每秒約 20 則 `agl=null`。**2.2** 開回放程式：第一則 heartbeat 還是 `no_depth`（有幀、MAVLink 還沒到），下一則起 `state=ok fps=30～31`；height 每秒 30～31 則、`agl=3.000`。**2.3～2.5** `suggest` 的 ack 7 ms 後到、再 207 ms 收到 `drop_suggestion ok=true`（`forward_m=0.000 depth_m=7.500`）；`next` 第二點 `forward_m=-2.250`，離第一點 2.25 m（排除半徑 2.0）；3 m 的 `check` 0.34 s 後 `ok=true reason=null`。**2.6～2.11** 停 MAVLink 後推薦、確認都 `no_px4`；停深度 1 秒後推薦 `no_depth`，恢復後 heartbeat 回 `ok fps=30`；停 MAVLink 1.6 秒後推薦 `no_px4`，恢復後推薦 `ok=true`；`--mavlink-offset-ms 2000` 推薦 `no_px4`（heartbeat 也是）；相隔 0.15 秒兩次 `check`，兩個都有 ack、只有 request_id=1 有結果；`--fps 5` 的 `check` `no_depth`、heartbeat `fps=5`。**2.12** `drop`＋`check`（id 0 不送）、`delay 500`，0.3 秒後 `check`（id 1）：只收到 1 的結果，0 的 300 ms 重送晚 500 ms 到，只回了 ack、沒有 0 的結果。**2.13** `restart` 後 `check`（id 0）、`suggest`（id 1）都有結果，`request_session_id` 是新的；殺掉假 server 重開，開發板沒動、`check` id 0 有結果。**2.14** 殺掉開發板重開：heartbeat 新的 `session_id`、`seq` 從頭都收到，`check` id 1 有結果；回放程式印 `disconnected`、`connected`，`ss` 只有 1 條連線。**2.14a** 320x240 的回放程式：`cannot reach …` 和 `lost …: corrupt frame header: got 320x240 payload_size 153600, camera.depth is 160x120 payload_size 38400` 各一次，之後每秒重連不重印；**2.14b** `depth_host` 設 172.17.0.250：`connect timed out`、`No route to host` 各一次，32 秒沒洗版；**2.14c** 每次連上送不同的亂數表頭、或分兩次送錯的表頭（各 10 秒）：`lost … corrupt frame header` 只印一次；**2.14d** 換正常回放程式：`connected` 一次、heartbeat `ok fps=30`，停掉後 `closed by peer`、`cannot reach` 照印。**2.15～2.21** 各一次：`zone-2x2-invalid` `hole`（`hole:10`）、`zone-row-invalid` `hole`（跟 2.15 一樣是 `hole:10`，網路上分不出整排 4 格，用逐像素的單元測試分）、`zone-4-cells-invalid` 和 `zone-all-invalid` `invalid_depth`（`invalid_depth:10`）、`check-8ok-2hole` `ok=true`、`check-7ok-3hole` `ok=false hole`（`hole:3`）、`check-4ok-3hole-3slope` `ok=false hole`（`hole:3,slope:3`，平手取 hole）。**2.22** 錄 3 m 平地（推薦、確認各一次，rec.bin 12 MB），三支 Ctrl-C 都 exit 0；`--replay-offline` 兩次輸出相同（350 行），跟假 server 的 log 檔 `diff` 無差別。**2.23** `--play` 播 313 幀、1428 則 MAVLink，印 `recording finished`；播的期間 height 都是 `agl=3.000`（播之前、播完後是 `null`），heartbeat `ok fps=30～31`，播完回 `no_depth`。**2.24** 剪掉最後 1007 bytes：離線回放（349 行）和 `--play`（312 幀）都印「最後一個輸入不完整」警告；假 server 的 log 當錄檔兩種模式都 `not a recording (bad header)`、結束碼 1。**2.25** `--record` 指到已存在的檔案：`refusing to overwrite`、結束碼 1、原檔 bytes 不變；320x240 的設定檔兩種模式都印 `recording was made with camera.depth 160x120, the config has 320x240`、結束碼 1。**2.26** 用亂數表頭的來源錄一份（好幀、壞表頭、重連、好幀），`--play` 印 4 次 `corrupt frame header … skipping until the recorded reconnect`，TCP 客戶端收到 85 個好幀、表頭全部合法、沒有多餘的位元組，播完 exit 0。**2.27** 七種錯的命令列都印一行原因加用法、結束碼 2（`7.5` 是 `'7.5' is not an option`）；**2.28** 按 `d`、`m`、`x`、`d` 印 `depth stopped`、`MAVLink stopped`、`depth resumed`，`x` 不理、不回顯，Ctrl-C 後 `icanon`、`echo`；**2.29** 背景執行：`jobs` 是執行中、打的字進 shell、`fg` 後 `d` 有反應、結束後還原；**2.30** bash 和 zsh 的 Ctrl-Z、`bg`、`kill -TERM %1` 都結束（`jobs` 空或已完成），再打 `abc`、方向鍵左、`X` 得到 `abXc`；**2.31** `printf 'dmd\n' \|` 依序印三行，管線關了 2 秒後程式還在跑；**2.32** Ctrl-Z、`fg`、`d` 馬上印 `depth stopped`，結束後還原。已知限制照舊：收幀途中重啟 server（§12）這次沒測；`--record` 在 H1V1 上不開。這次是 Claude 一個人跑，沒有 QA 子代理獨立重跑；還沒給 server 組看（M2 09 的第 3 項） |
| 2026-12-26 | 7c909ff＋M3 01 未 commit 的 `sim/` | M3 01 九宮格、3.2 | 通過 | Claude 跑（pc-release，PX4 `8fe762a`＋Jetty，`ogre2`，`x500_rescue`）：heartbeat `ok`、深度 10.0 Hz、`ATTITUDE` 99.9 Hz、`LOCAL_POSITION_NED` 30.0 Hz；`time_boot_ms` − Gazebo sim time −4～16 ms；`agl` 跟同一時刻的真值差，約 4 m 和 7.4 m 都在 1 mm 內（各 61 筆）；4 m 推薦、確認都 `ok=true`，7.5 m 推薦 `ok=true`、確認 `too_high`；錄檔離線回放跟假 server 的 log 完全相同 |
| 2026-12-26 | 7c909ff＋M3 01 未 commit 的 `sim/` | M3 01 育樂街 D14 | 通過 | Claude 跑（同上，`tainan_quake_yule`，碰撞模型補過法向量）：從 H 巡航 30 m 飛到 D14、降到相機離地 4.5 m，確認 `ok=true`；heartbeat 65 次 `ok`、`fps` 都是 10；`agl` 跟真值差 1 mm 內（50 筆）；真值離 D14 平均 0.21 m；離線回放跟假 server 的 log 完全相同 |
