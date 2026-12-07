# 03: server 訊息的暫定編碼、height、heartbeat

Status: ready-for-agent
Blocked by: 01

**What to build:** 開發板持續送 `height` 和 1 Hz 的 `heartbeat` 給假 server，假 server 解碼後印出來。沒有資料時 heartbeat 照送、狀態是 `no_depth`、`timestamp` 沒有值（manual-tests 2.1、2.2）。

**Seams:** `link` 的編碼

- [ ] `link` 的 server 訊息：每種訊息一個 struct，編碼、解碼各一份；enum ↔ 線上代碼的對應只有一份（G-3）；照 M2 spec 的暫定編碼表，種類編號寫成具名常數並註明暫定
- [ ] 單元測試：每種訊息編碼再解碼相同；長度照暫定表手算；「沒有值」（`timestamp`、`agl`、`frame_timestamp`、`height_diff_m`）、`ok=false` 的位置欄位、`counts` 的邊界
- [ ] 開發板送 `height`（核心每產生一個就送；狀態不是 `ok` 時限 10 Hz）和 `heartbeat`（`state`、最近 1 秒的深度幀數）；`session_id` 啟動時隨機產生，`seq` 每種各自遞增
- [ ] 假 server：收、解碼、每則印一行（height／heartbeat 預設只印摘要），同時寫檔
- [ ] 設定檔加上 server 的 IP、port 和開發板收 server 的 port（不用 4444，§13）
- [ ] 手動：manual-tests 2.1、2.2 通過，記在紀錄表
- [ ] `pc-debug`、`pc-release`、`h1v1`＋qemu 測試通過

## Comments
