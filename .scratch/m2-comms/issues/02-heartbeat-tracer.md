# 02: heartbeat 送到假 server

Status: ready-for-agent
Blocked by: 01

**What to build:** 只開開發板程式和假 server，假 server 每秒收到一則 heartbeat，解碼後印出 `state` = `no_depth`、`timestamp` 沒有值，同時寫進檔案（manual-tests 2.1）。這是 M2 的 tracer bullet：`link` 骨架、暫定編碼、開發板的 poll 迴圈、假 server 一次打通。

**Seams:** 開發板端 `link`（M2 spec 的 Testing Decisions，唯一的接縫）

- [ ] `src/link` 建好，相依方向照 CODING_STANDARDS A-1；不開 socket、不讀時鐘
- [ ] 開發板端 `link`：從 `Config` 和 `session_id` 建立，內含 `DecisionCore`；「時間前進」進、要送給 server 的 datagram 出；1 Hz heartbeat，`state` 取最近一次時間前進的結果（沒回高度就是 `ok`），`fps` 先是 0
- [ ] server 端 `link`：收 datagram、解碼
- [ ] 暫定編碼（M2 spec「暫定編碼」）：外層欄位和 heartbeat；種類編號是具名常數並註明暫定；enum ↔ 線上代碼只有一份
- [ ] 測試（開發板端對 server 端）：沒有資料時 1 Hz、`no_depth`、`timestamp` 沒有值；`seq` 遞增；長度照暫定表手算
- [ ] 開發板程式：單執行緒 poll，每 50 ms 時間前進；`session_id` 啟動時隨機產生；送到設定檔的 server IP、port
- [ ] 假 server：綁設定的 port，每則印一行（spec 字串用 01 的函式），寫檔
- [ ] 手動：manual-tests 2.1 通過，記在紀錄表；manual-tests 補上啟動指令
- [ ] README 的目錄和執行方式更新
- [ ] `pc-debug`、`pc-release`、`h1v1`＋qemu 測試通過

## Comments
