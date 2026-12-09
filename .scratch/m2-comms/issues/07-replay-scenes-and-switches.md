# 07: 回放程式的場景和開關

Status: ready-for-agent
Closed: 2026-12-09
Blocked by: 05

**What to build:** 回放程式能選 manual-tests 用到的每個場景，啟動時指定 FPS 和 MAVLink 時間偏移，執行中按鍵停掉、恢復深度或 MAVLink，讓 M1 測過的異常和回放場景能走網路複驗（manual-tests 2.6～2.11、2.15～2.21）。

- [x] 具名場景：平地 3 m、7.5 m；Z 內 2×2 格、一整排延伸到外圈外、4 個分開的格、整片 Z 改成 0；確認用的 10 幀序列 8 合格＋2 `hole`、7＋3 `hole`、4＋3 `hole`＋3 `slope`
- [x] 命令列：FPS、MAVLink 時間偏移（例：＋2 秒）
- [x] 執行中按鍵：停掉／恢復深度、停掉／恢復 MAVLink
- [x] 手動：manual-tests 2.6～2.11、2.15～2.21 通過，記在紀錄表；manual-tests 補上實際指令
- [x] `pc-debug`、`pc-release`、`h1v1`＋qemu 測試通過

## Comments

2026-12-09（實作完成，分支 `feat/m2-07-replay-scenes-and-switches`，commits 9085bd4、a5e196e、a64da5f、d506b4e、30cb8a3、aa1b1ba、4a82797、3e2de42；還沒合併，所以 checkbox 和 Status 先照合併前，等合併時再確認）：

- 實作：`src/synthetic/scenes.*`（9 個具名場景：`flat-3m`、`flat-7.5m`、`zone-2x2-invalid`、`zone-row-invalid`、`zone-4-cells-invalid`、`zone-all-invalid`、`check-8ok-2hole`、`check-7ok-3hole`、`check-4ok-3hole-3slope`；確認用的是 10 幀循環序列，不管從哪一幀開始收各種幀的數量都一樣）、回放程式 `--scene`／`--fps`／`--mavlink-offset-ms` 和執行中按鍵 `d`（深度）、`m`（MAVLink）。manual-tests 補上指令、2.15～2.21 的 `--scene`、2.27～2.32（命令列和終端機行為）和紀錄表。
- 使用者決定（實作前）：
  - 場景用 `DecisionCore` 測（`tests/test_synthetic_scenes.cpp`），不另開接縫（O1）：每個場景的結果、10 幀序列從 10 個起點開始收、改成 0 的像素逐像素對。
  - 命令列：M2 05 的位置參數（平地高度）換成 `--scene <名字>`，預設 `flat-3m`（O1）。
  - 按鍵：stdin 是終端機時單鍵立即生效，不用 Enter；不是終端機（管線）時逐字元讀（O1）。
- 命令列的細節（沒要求但選了）：`--fps` 1～1000，`--mavlink-offset-ms` ±1e9，負偏移的前幾秒不送 MAVLink（`time_boot_ms` 是無號的）；`--play` 不能跟 `--scene`、`--fps`、`--mavlink-offset-ms` 一起用；停掉深度時幀編號不增加、sim time 照走。
- QA：獨立子代理三輪，最後一輪（aa1b1ba）通過，沒有 fail。第一輪 fail：背景（`&`）執行時在 shell 打字會被 SIGTTIN 停掉，已修（a64da5f）。
- Code review：三輪都是 host-only（Claude 同族，沒有外部 peer）。第一輪（a5e196e 之前的三個 commit）Verdict: Ready，無 P0／P1，P2 兩個：紀錄表沒補（本次補了）、8／7／4 幀的數量要連續 10 幀（manual-tests 註明、QA 每個場景 3～4 次都穩）；P3 修了：重複的 `kPi`、合成深度的迴圈抽成 `synthesize_variants`、場景名字和場景只對應一次、幾何尺寸取名字、`Switches on` 改名、`zone-row-invalid` 改成整排 4 格（原本只蓋 Z 的 2 格）、舊位置參數的訊息。第二輪（a64da5f..aa1b1ba）Verdict: Ready，P2：`~KeyInput` 在背景收到結束訊號時 `tcsetattr` 被 SIGTTOU 停住（修：暫時忽略 SIGTTOU）。第三輪（aa1b1ba..4a82797）Verdict: Ready，P2：還原終端機時只看 ICANON、ECHO 會蓋掉 readline 提示列（bash 重現 3／3，修：記住設的整組 termios 比對，3e2de42）；P3 修了：「是不是逐字元模式」的判斷只寫一份、Ctrl-Z 再 `fg` 重新進單鍵模式、`still_ours` 的說明。最後的修正（3e2de42）沒有再跑獨立 QA 和 review，只有我自己在 tmux 驗過 2.28～2.32。
- 沒修（等使用者決定）：
  - **S-5 P3** 測試挑幀的算式 `scene.cycle[(phase + id) % scene.cycle.size()]` 跟回放程式的挑幀寫了兩份（回放迴圈依 spec 只手動驗）。
  - **A-3 P3** `kill -9` 或 ASan abort 時終端機會留在逐字元模式（shell 下一個提示會還原）。
  - **P-5 P3** 沒要求但加的：命令列上限、`--play` 不能跟其他選項並用、負偏移、前景檢查。
  - **P3（不在這次 diff）** `src/program/stop_signal.h` 只接 SIGINT、SIGTERM，Ctrl-\（SIGQUIT）或關終端機（SIGHUP）時回放程式不執行 `~KeyInput`，終端機留在逐字元模式；`dev_board`、`fake_server` 也共用這個檔。
- 驗證：pc-debug（ASan＋UBSan）、pc-release ctest 全過；h1v1 交叉編譯＋qemu 跑 `dev_board_tests` 全過（337 個測試案例）。manual-tests 2.6～2.11、2.15～2.21、2.27～2.32 通過，記在紀錄表。
- 變異測試：`scenes.cpp` 10 個變異，7 個一開始就紅；剩下 3 個（`zone-4-cells` 其中一格移位、整片 Z 少一條、`pixels_over` 少一列）在加了逐像素的測試後全部變紅。

2026-12-09（使用者決定，code review 剩下的 P3）：全部 O1（接受、不改）。
- S-5 測試挑幀的算式跟回放程式寫了兩份：接受（回放迴圈依 spec 只手動驗）。
- A-3 `kill -9`／ASan abort 時終端機留在逐字元模式：接受（shell 下一個提示會還原）。
- P-5 沒要求但加的（`--fps` 上限 1000、偏移 ±1e9、負偏移、`--play` 不能跟其他選項並用）：接受。
- `src/program/stop_signal.h` 沒接 SIGQUIT、SIGHUP：接受，不另開 ticket。
- 最後的修正（3e2de42）再跑一次獨立 QA。

2026-12-09：Merged in https://github.com/i0cRAY/dev_board/pull/23（squash，`300cccc`）。PR 的 pc-debug、pc-release 都過；h1v1＋qemu 是本機跑的（CI 沒有工具鏈）。
