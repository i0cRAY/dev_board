# 05: 推薦和確認請求、結果、ack

Status: ready-for-agent
Blocked by: 04

**What to build:** 在假 server 打 `suggest`、`next`、`check`，開發板馬上回 ack，之後送回推薦或確認的結果，假 server 回 ack。網路正常時「推薦 → 換一個 → 確認」跑得完（manual-tests 2.3～2.5）。

**Seams:** 開發板端 `link`（M2 spec 的 Testing Decisions，唯一的接縫）

- [ ] 暫定編碼加上 `suggest_request`、`check_request`、`ack`、`drop_suggestion`、`drop_check`：「沒有值」、`ok=false` 的位置欄位、`counts` 固定陣列照 M2 spec
- [ ] 開發板端 `link`：請求轉成核心的事件，馬上回 ack；結果帶 `request_session_id` 送出
- [ ] server 端 `link`：送推薦、換一個（`exclude_last`）、確認；收到結果回 ack
- [ ] 測試：推薦找到、找不到（`counts` 四個都列）、確認合格、不合格（只列出現過的）、換一個離第一點 ≥ 排除半徑
- [ ] 假 server 指令 `suggest`、`next`、`check`
- [ ] 手動：manual-tests 2.3～2.5 通過，記在紀錄表
- [ ] `pc-debug`、`pc-release`、`h1v1`＋qemu 測試通過

## Comments

2026-12-08（使用者決定，開工前）：

- manual-tests 2.3 要「回放 7.5 m」，但回放程式只有平地 3 m，場景排在 M2 07：決定 O1，回放程式先加一個命令列參數指定平地高度（預設 3 m），M2 07 再換成具名場景。理由：改動最小，05 的手動驗收照清單跑得完。代價：07 會改到這個參數。
