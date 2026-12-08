# 04: MAVLink 和 height

Status: ready-for-agent
Closed: 2026-12-08
Blocked by: 03

**What to build:** 回放程式照 PX4 onboard 的頻率送姿態和位置，開發板只收；假 server 看到 heartbeat 變 `ok`，持續收到 `height`，平地 3 m 時 `agl` ≈ 3.0（manual-tests 2.2）。

**Seams:** 開發板端 `link`（M2 spec 的 Testing Decisions，唯一的接縫）

- [x] 開發板端 `link` 收 MAVLink datagram：只取 `ATTITUDE`、`LOCAL_POSITION_NED`（含 vx、vy），其他忽略
- [x] `height`：核心回一個就送一個；`agl` 沒有值時照送；暫定編碼加上 `height`
- [x] 測試（MAVLink 用 c_library_v2 編）：3 m 平地 `agl` ≈ 3.0、`state` `ok`；量不到時 `agl` 沒有值；不認得的 MAVLink 訊息不影響結果
- [x] 開發板程式：綁設定檔的 MAVLink port，只收不送；設定檔的 `mavlink_port` 預設改成 14541（14540 是 server 在用，§4）
- [x] 回放程式：送 `ATTITUDE` 100 Hz、`LOCAL_POSITION_NED` 30 Hz，`time_boot_ms` 跟深度幀的 sim time 同一個零點
- [x] 手動：manual-tests 2.2 通過，記在紀錄表
- [x] `pc-debug`、`pc-release`、`h1v1`＋qemu 測試通過

## Comments

2026-12-08（使用者決定，開工前）：

- 回放程式送 MAVLink 的目的 IP（M2 spec 寫「設定的 IP、port」，但設定檔沒有開發板的 IP）：決定 O1，設定檔 `network` 加 `board_host`（預設 127.0.0.1）。回放程式送 MAVLink、M2 05 假 server 送請求都用它。開發板程式自己用不到，但照樣檢查格式。理由：符合 spec「設定的 IP」，PC 換 H1V1 只改設定檔。
- 假 server 怎麼印 `height`（M2 spec Q7「height／heartbeat 預設只印摘要」沒寫摘要的樣子）：決定 O1，螢幕每秒一行摘要（這 1 秒收到幾則、幾則沒有值、最後一則的 `agl`），檔案照樣每則一行（逐筆比對用）。heartbeat 本來就 1 Hz，照舊每則一行。代價：螢幕跟檔案的內容不再一樣。

2026-12-08（使用者決定 review 的四項，570f378..76b062f 的 Standards P3）：

- S3 開 UDP socket、bind 的流程寫了兩份（`src/dev_board/main.cpp` 的 `MavlinkSocket`、`src/fake_server/main.cpp` 的 `BoardSocket`）：決定 O2，這次接受。M2 05 開發板綁 `command_port` 出現第三份時，抽成 `src/program` 的 `bind_udp(port)`，同時改 A-1 對 `program` 的說明。理由：A-8，等真的有第三份再抽。
- S4 「照排定時間往後排，落後超過一個週期就從現在重排」寫了兩份（`src/replay/main.cpp` 的 `Schedule`、`src/link/board_link.cpp` 排 heartbeat）：決定 O1，接受。理由：一個是協定的 1 Hz，一個是模擬來源的頻率，語意不同；搬進 link 會讓 replay 依賴 link 的內部標頭。
- S5 打包 ATTITUDE、LOCAL_POSITION_NED 的程式寫了兩份（`src/replay/main.cpp`、`tests/test_link_mavlink_height.cpp`）：決定 O1，接受。理由：測試的編碼器要跟被測的程式分開，才是獨立的對照（E-1）；開發板只收不送（Q8），link 不加編碼介面。
- S6 `Height` 跟 `MessageType::height` 的對應在 `src/link/wire.cpp` 的編碼、解碼各寫一次：決定 O2，延到 M2 05。加五種訊息時，改成一張表（payload 型別 → 種類、長度、讀法），編碼和解碼都查它。理由：M2 05 才看得出這張表要長什麼樣子。

2026-12-08（實作，分支 `feat/m2-04-mavlink-and-height`，從 570f378 開始）：

- 驗證：
  - `pc-debug`、`pc-release` ctest 在 efd893b 全過。
  - `h1v1`＋qemu 在 76b062f 跑過，251 個案例全過；在 efd893b 又跑了一次，252 個案例全過，交叉編譯沒有警告。
  - manual-tests 2.2 在 5ae8213 通過，已記在紀錄表。follow-up QA 在 3e8eb6e 重跑 2.1、2.2、2.14a～2.14d，都通過（這個分支改到了 `depth_connection.cpp`）。
  - QA 跑了兩輪，都通過：76b062f 一輪，修正之後在 3e8eb6e 一輪。
- 實作時的解讀（spec 沒寫到的細節）：
  - §9.1 外層的 `timestamp` 取最後收到的深度幀或 PX4 訊息的時間，不取最大值。所以它不一定遞增：ATTITUDE 是 100 Hz，比深度幀新；MAVLink 加了時間偏移時，它也會跟著跳。
  - `seq` 是所有訊息種類共用的一個計數器，height 和 heartbeat 一起遞增（§9.1 寫的是每個發送端各自遞增）。
  - 每個 MAVLink datagram 都從頭解析，裡面每一則都收。PX4 會把幾則湊成一個封包送。CRC 錯的、或被切在兩個 datagram 之間的訊息不收。
  - 開發板程式一次醒來最多收 64 個 MAVLink datagram。`sendto server` 一直失敗時只印一次，送成功之後再失敗才再印（review A1）。
  - 狀態不是 `ok` 時，每次時間前進（50 ms）都送一則 `agl` 沒有值的 height。PX4 不能用的時候，深度幀也會各回一則，加起來每秒約 50 則（M2 spec「不另外限速」）。
- Review：
  - 第一輪（570f378..76b062f）：Ready。修掉的：SP1 → ab2110b，A1 → f3d8822，A2、S1 → 47e8408，S2 → 3e8eb6e。S3～S6 照上面使用者的決定處理。SP2（h1v1 的證據）見上面的驗證。
  - 第二輪（76b062f..3e8eb6e）：Ready。修掉的：R2-SP2、R2-S2 → efd893b（只改註解）。R2-S1 照下面使用者的決定處理。R2-SP1 就是這一則的下一點。
- SP1 只做了一部分，剩下的延到 M2 05：vx、vy 有交給核心，這一點用「速度是 NaN 時整筆位置不收」驗證了。但 vx、vy 對調時 M2 04 送出的東西看不出差別，要等 M2 05 drop_check 的 `moving`（§7）測試。同樣要等 M2 05 推薦點的世界座標才驗得到的還有：yaw、`LOCAL_POSITION_NED` 的 x、y 對調（TDD 的 mutation 存活項目）。

2026-12-08（使用者決定 review 第二輪 R2-S1）：

- 「sendto 失敗只印一次、送成功之後再失敗才再印」的寫法有兩份（`src/dev_board/main.cpp` 送給 server、`src/replay/main.cpp` 送 MAVLink）：決定 O1，併進 S3。M2 05 把 UDP 綁定抽成 `src/program` 時一起放進去，在那之前兩份要一起改。理由：跟 S3 是同一批 UDP 小工具。

2026-12-08（關閉）：Merged in https://github.com/i0cRAY/dev_board/pull/19. merge 後的 main（382fc5b）跟 PR 的 head（efd893b）是同一棵樹，`h1v1`＋qemu 在 efd893b 跑過：252 個測試案例全過。
