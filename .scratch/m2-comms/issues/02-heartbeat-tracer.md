# 02: heartbeat 送到假 server

Status: ready-for-agent
Closed: 2026-12-08
Blocked by: 01

**What to build:** 只開開發板程式和假 server，假 server 每秒收到一則 heartbeat，解碼後印出 `state` = `no_depth`、`timestamp` 沒有值，同時寫進檔案（manual-tests 2.1）。這是 M2 的 tracer bullet：`link` 骨架、暫定編碼、開發板的 poll 迴圈、假 server 一次打通。

**Seams:** 開發板端 `link`（M2 spec 的 Testing Decisions，唯一的接縫）

- [x] `src/link` 建好，相依方向照 CODING_STANDARDS A-1；不開 socket、不讀時鐘
- [x] 開發板端 `link`：從 `Config` 和 `session_id` 建立，內含 `DecisionCore`；「時間前進」進、要送給 server 的 datagram 出；1 Hz heartbeat，`state` 取最近一次時間前進的結果（沒回高度就是 `ok`），`fps` 先是 0
- [x] server 端 `link`：收 datagram、解碼
- [x] 暫定編碼（M2 spec「暫定編碼」）：外層欄位和 heartbeat；種類編號是具名常數並註明暫定；enum ↔ 線上代碼只有一份
- [x] 測試（開發板端對 server 端）：沒有資料時 1 Hz、`no_depth`、`timestamp` 沒有值；`seq` 遞增；長度照暫定表手算
- [x] 開發板程式：單執行緒 poll，每 50 ms 時間前進；`session_id` 啟動時隨機產生；送到設定檔的 server IP、port
- [x] 假 server：綁設定的 port，每則印一行（spec 字串用 01 的函式），寫檔
- [x] 手動：manual-tests 2.1 通過，記在紀錄表；manual-tests 補上啟動指令
- [x] README 的目錄和執行方式更新
- [x] `pc-debug`、`pc-release`、`h1v1`＋qemu 測試通過

## Comments

2026-12-07（實作，分支 `feat/m2-02-heartbeat-tracer`）：

- 驗證：`pc-debug`、`pc-release` ctest 全過，`h1v1` 用 qemu 跑 213 個測試案例全過（6e18d5a）；manual-tests 2.1 在 fe7ce8f 和 6e18d5a 各跑一次，都通過，記在紀錄表。QA 三輪，最後一輪 Passes QA（第一輪的失敗：第二個假 server 綁不到 port 前就清掉紀錄檔，966699a 修掉）。
- 實作時的解讀（spec 沒寫到的細節）：
  - heartbeat 從上一次排定的時間往後排，時間前進晚一點時間隔不會變長；時間前進中斷超過一個週期時從現在重排，不補送
  - 第一則 heartbeat 在第一次時間前進時就送；`seq` 從 0 開始，所有訊息種類共用一個
  - 暫定編碼：`fps` 用 u16；`timestamp` 沒有值時旗標 0、後面 8 bytes 填 0（解碼時不看這 8 bytes）；旗標不是 0 或 1 的 datagram 整則不收
  - 開發板程式時間前進的週期取 50 ms 和 `timing.interpolation_max_ms` 的較小值（核心要求至少每 `interpolation_max_ms` 一次，設定檔允許設得比 50 小）
- 02 走不到、等之後的 ticket 才有測試的分支：`state` 是 `ok`（要有深度和 PX4，04）、編碼 `timestamp` 有值（要收到深度幀或 PX4，03、04）
- Review：第一輪（802126d..966699a）、第二輪（966699a..6c3f52f）都是 Ready，只有 P3。已修：A-1 的圖（S1）、單位後綴（S2）、DataState 代碼改 switch 加編譯時檢查（A2、F1）、假 server 寫檔失敗報錯和 Ctrl-C（A1、A3）、`ok` 的解碼測試（F2）。停止訊號的程式碼兩份（S3）、「照時間表排」的邏輯兩份（S4）等使用者決定。

2026-12-08（使用者決定 review 的 S3、S4）：

- S3（`src/dev_board/main.cpp`、`src/fake_server/main.cpp` 各有一份 `g_stop`、`request_stop`、`handle_stop_signals`）：先接受。03 的回放程式出現第三份時，再抽成各程式共用的小檔。理由：現在只有兩份，第三份出現時才看得出共用的部分該長什麼樣。
- S4（`src/link/board_link.cpp` 的 heartbeat 排程和 `src/dev_board/main.cpp` 的時間前進排程，都是「照時間表排、落後就從現在重排」）：先接受。05、06 的 300 ms 重送也要排程時，再在 `link` 裡抽一個小型別。理由同上，而且現在抽出來會讓主程式為了 4 行依賴 `link` 的排程工具。

2026-12-08（關閉）：Merged in https://github.com/i0cRAY/dev_board/pull/16.
