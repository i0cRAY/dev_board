# 04: 推薦和確認請求：ack、重送、去重、session、結果快取

Status: ready-for-agent
Blocked by: 02, 03

**What to build:** 在假 server 打 `suggest`、`next`、`check`，開發板回 ack 和結果；掉包時兩邊照 §9.1 重送，重送不會算兩次；任何一邊重啟都不會把新訊息當成舊的（manual-tests 2.3～2.5、2.12～2.14）。

**Seams:** 開發板端 `link`（M2 spec 的 Testing Decisions，唯一的接縫）

- [ ] 開發板這一端（§9.1）：收到請求馬上回 ack；（`session_id`, `request_id`, `type`）去重；還在算只回 ack；算完重送快取（最近 16 筆）；比同類指令目前最大的還小的 `request_id` 只回 ack；結果 300 ms 沒 ack 重送最多 3 次；結果帶 `request_session_id`；`session_id` 換了清掉記錄和快取、停止重送
- [ ] server 那一端（假 server 用）：請求 300 ms 沒 ack 重送最多 3 次；新的同類指令停止重送舊的；收到結果回 ack；不是正在等的照樣 ack 但丟掉；`request_session_id` 不同就丟掉；ack 後 2.5 秒沒結果用同一個 `request_id` 再送一次
- [ ] 測試（開發板端 `link` 對 server 端 `link`，記憶體通道可以掉包、延遲、重複、對調，時間由測試給）：上面每一條，加上第 17 筆擠掉第 1 筆、`seq` 去舊只用在 height／heartbeat
- [ ] 假 server 指令：`suggest`、`next`（`exclude_last`）、`check`、`drop`（下一則不送）、`delay <ms>`（下一則晚 N ms 送，manual-tests 2.12）、`restart`（換 `session_id`，`seq`、`request_id` 從頭開始）
- [ ] 手動：manual-tests 2.3～2.5、2.12～2.14 通過，記在紀錄表（server 在確認收幀途中重啟是已知限制，spec §12）
- [ ] `pc-debug`、`pc-release`、`h1v1`＋qemu 測試通過

## Comments
