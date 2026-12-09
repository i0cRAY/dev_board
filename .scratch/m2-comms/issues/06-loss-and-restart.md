# 06: 掉包和重啟：重送、去重、結果快取、session

Status: ready-for-agent
Blocked by: 05

**What to build:** 請求、ack、結果任何一則掉包或晚到，兩邊照 §9.1 重送，重送不會算兩次；任一邊重啟後，新訊息不會因為 `seq`、`request_id` 從頭開始而被丟掉（manual-tests 2.12～2.14）。

**Seams:** 開發板端 `link`（M2 spec 的 Testing Decisions，唯一的接縫）

- [ ] 開發板端：（`session_id`, `request_id`, `type`）去重；還在算只回 ack；已算完回 ack 並重送快取（最近 16 筆）；比同類指令目前最大的還小的 `request_id` 只回 ack；結果 300 ms 沒 ack 重送最多 3 次；`session_id` 換了清掉記錄和快取、停止重送；height／heartbeat 用 `seq` 去舊
- [ ] server 端：請求 300 ms 沒 ack 重送最多 3 次；新的同類指令停止重送舊的；不是正在等的 `request_id` 照樣 ack 但丟掉；`request_session_id` 不同就丟掉；ack 後 2.5 秒沒結果用同一個 `request_id` 再送一次
- [ ] 測試（記憶體通道掉包、延遲、重複、對調）：上面每一條，加上第 17 筆擠掉第 1 筆、15 掉包後送 16 再讓 15 晚到只回 16
- [ ] 假 server 指令 `drop`（下一則不送）、`delay <ms>`（下一則晚 N ms 送）、`restart`（換 `session_id`，`seq`、`request_id` 從頭開始）
- [ ] 手動：manual-tests 2.12～2.14 通過，記在紀錄表（確認收幀途中重啟 server 是已知限制，spec §12）
- [ ] `pc-debug`、`pc-release`、`h1v1`＋qemu 測試通過

## Comments

2026-12-09（使用者決定，開工前，§9.1 沒寫清楚的兩處）：

- 從快取重送結果（重複的請求到、已算完）：這一次也照 §9.1 結果的規則，300 ms 沒收到 ack 就重送、最多 3 次，從頭算（O1）。理由：server 等結果逾時只會再問一次，再問的結果又掉包就直接失敗。代價：多一條規則的解讀。
- server 等結果逾時再問的那一個請求：跟一般請求一樣，300 ms 沒 ack 重送最多 3 次；每個請求只再問一次；不做「再 1 秒沒有 XR 顯示失敗」（那是 XR 的顯示），晚到的結果照樣收（O1）。
