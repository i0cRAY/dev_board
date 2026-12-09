# 06: 掉包和重啟：重送、去重、結果快取、session

Status: ready-for-agent
Closed: 2026-12-09
Blocked by: 05

**What to build:** 請求、ack、結果任何一則掉包或晚到，兩邊照 §9.1 重送，重送不會算兩次；任一邊重啟後，新訊息不會因為 `seq`、`request_id` 從頭開始而被丟掉（manual-tests 2.12～2.14）。

**Seams:** 開發板端 `link`（M2 spec 的 Testing Decisions，唯一的接縫）

- [x] 開發板端：（`session_id`, `request_id`, `type`）去重；還在算只回 ack；已算完回 ack 並重送快取（最近 16 筆）；比同類指令目前最大的還小的 `request_id` 只回 ack；結果 300 ms 沒 ack 重送最多 3 次；`session_id` 換了清掉記錄和快取、停止重送；height／heartbeat 用 `seq` 去舊
- [x] server 端：請求 300 ms 沒 ack 重送最多 3 次；新的同類指令停止重送舊的；不是正在等的 `request_id` 照樣 ack 但丟掉；`request_session_id` 不同就丟掉；ack 後 2.5 秒沒結果用同一個 `request_id` 再送一次
- [x] 測試（記憶體通道掉包、延遲、重複、對調）：上面每一條，加上第 17 筆擠掉第 1 筆、15 掉包後送 16 再讓 15 晚到只回 16
- [x] 假 server 指令 `drop`（下一則不送）、`delay <ms>`（下一則晚 N ms 送）、`restart`（換 `session_id`，`seq`、`request_id` 從頭開始）
- [x] 手動：manual-tests 2.12～2.14 通過，記在紀錄表（確認收幀途中重啟 server 是已知限制，spec §12）
- [x] `pc-debug`、`pc-release`、`h1v1`＋qemu 測試通過

## Comments

2026-12-09（使用者決定，開工前，§9.1 沒寫清楚的兩處）：

- 從快取重送結果（重複的請求到、已算完）：這一次也照 §9.1 結果的規則，300 ms 沒收到 ack 就重送、最多 3 次，從頭算（O1）。理由：server 等結果逾時只會再問一次，再問的結果又掉包就直接失敗。代價：多一條規則的解讀。
- server 等結果逾時再問的那一個請求：跟一般請求一樣，300 ms 沒 ack 重送最多 3 次；每個請求只再問一次；不做「再 1 秒沒有 XR 顯示失敗」（那是 XR 的顯示），晚到的結果照樣收（O1）。

2026-12-09（QA 通過；code review 第一輪，913afca..b34c748，Verdict: Ready，零個 P0／P1）：

- 使用者決定 O1：晚到的舊 session datagram 讓 session 切回舊的（Adversarial P3，Spec (c)），照 §9.1 字面，記進 dev_board_spec.md §12 的已知限制，不改協議。理由：session_id 是隨機數沒有大小，要擋得改協議（例如換 session 後 N 秒內忽略舊的，N 是自己挑的）；只在重啟前後的 datagram 對調時發生，後果是多算一次，結果的 `request_session_id` 仍然正確。
- 使用者決定：Standards 的 Data Clumps、Divergent Change（G-2）、A-7（`admit`、`ServerLink::on_datagram` 一個函式做好幾條規則，都不到 60 行）、重送最慢 350 ms（只在開發板每 50 ms 的時間前進檢查）都接受不改。理由：只有一個呼叫端，抽出來是只有一個用處的型別（A-8）；G-2 說 M2 再加功能時再看；300 ms × 3 的目的不受 50 ms 影響。要改快取和重送的邏輯時，一起考慮抽成獨立的狀態機。
- 開發板端那條「height／heartbeat 用 `seq` 去舊」實際做在 server 端 link（`ServerLink::on_datagram`）：收 height、heartbeat 的是 server，開發板收到的請求和 ack 不看 `seq`（§9.1）。
- 沒要求但加了的小東西：`delay` 最多 60000 ms（擋掉打錯的數字）；假 server 在螢幕上印 `discarded`、`resent`、`delayed`，依 §9.1 丟掉的訊息不寫進 log（log 用來逐筆比對）；server 重啟前收到的請求，重啟後才算出的結果送一次，不進快取也不重送（§9.1 停止重送上一個 session 的結果、§12）；`ServerLink::Received::accepted` 和 `Request::payload` 是新的公開欄位（假 server 印訊息、測試用）。
- review 補的測試（P2，變異測試找到）：seq 剛好跟上一則一樣的 height 照收；舊請求晚到的 ack 不會讓新請求停止重送。
- 變異測試留下的等價變異：`ServerLink` 的 height／heartbeat 兩個 seq 欄位互換名字（`s10_swap`）：兩個欄位還是各自獨立，沒有輸入分得出來。
- 驗證：pc-debug、pc-release ctest 全過；h1v1 交叉編譯＋qemu 跑 dev_board_tests 全過。manual-tests 2.12～2.14 在 b6e1ced 通過，記在紀錄表；QA（pc-debug，子代理獨立跑）沒有 fail，額外跑了錯誤的 `delay` 參數、連續 drop／delay、drop 在 ack 上、結果掉包後 2.5 秒再問、開發板沒開時請求重送。

2026-12-09（關閉）：Merged in https://github.com/i0cRAY/dev_board/pull/21（squash，b07cc62）。CI（pc-debug、pc-release）在 PR 的 head（fab6e29）全綠；`h1v1`＋qemu 在 fab6e29 跑過（310 個測試案例全過，squash merge 的樹跟 PR head 相同）。
