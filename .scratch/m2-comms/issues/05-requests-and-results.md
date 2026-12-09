# 05: 推薦和確認請求、結果、ack

Status: ready-for-agent
Closed: 2026-12-09
Blocked by: 04

**What to build:** 在假 server 打 `suggest`、`next`、`check`，開發板馬上回 ack，之後送回推薦或確認的結果，假 server 回 ack。網路正常時「推薦 → 換一個 → 確認」跑得完（manual-tests 2.3～2.5）。

**Seams:** 開發板端 `link`（M2 spec 的 Testing Decisions，唯一的接縫）

- [x] 暫定編碼加上 `suggest_request`、`check_request`、`ack`、`drop_suggestion`、`drop_check`：「沒有值」、`ok=false` 的位置欄位、`counts` 固定陣列照 M2 spec
- [x] 開發板端 `link`：請求轉成核心的事件，馬上回 ack；結果帶 `request_session_id` 送出
- [x] server 端 `link`：送推薦、換一個（`exclude_last`）、確認；收到結果回 ack
- [x] 測試：推薦找到、找不到（`counts` 四個都列）、確認合格、不合格（只列出現過的）、換一個離第一點 ≥ 排除半徑
- [x] 假 server 指令 `suggest`、`next`、`check`
- [x] 手動：manual-tests 2.3～2.5 通過，記在紀錄表
- [x] `pc-debug`、`pc-release`、`h1v1`＋qemu 測試通過

## Comments

2026-12-08（使用者決定，開工前）：

- manual-tests 2.3 要「回放 7.5 m」，但回放程式只有平地 3 m，場景排在 M2 07：決定 O1，回放程式先加一個命令列參數指定平地高度（預設 3 m），M2 07 再換成具名場景。理由：改動最小，05 的手動驗收照清單跑得完。代價：07 會改到這個參數。

2026-12-08（實作中的決定，QA S9）：

- 第一版收到請求就交給核心，ack 和結果在核心算完後一起送：pc-debug 推薦的 ack 晚 260 ms（§9.1 要「馬上」回 ack）。改成請求只回 ack、排隊，下一個事件（時間前進、深度、MAVLink）一開頭才用收到時的「現在」交給核心（0208a4f）。核心看到的事件順序和時間跟馬上交給它一樣。代價：結果最多晚一次時間前進（50 ms）才算。
- 已知限制，沒有修：一次排了好幾個推薦請求時每個都會算完整的推薦（核心的約定是新的取代等待中的，但每次 on_suggest_request 會先用最新一幀算一次）。QA 在 pc-debug 連送 5 個推薦花了 1.2 s。後續 QA（8f98798）又看到：2 個以上推薦和 1 個確認一起到時，算推薦的這段時間收不到新的幀，超過 data_max_age_ms（500 ms），確認回 `no_depth`（7.5 m 應該是 `too_high`）；只有 1 個推薦加確認時正確。8bbff74 也一樣，不是 review 的修正造成的。server 正常不會連送；要改的話可以讓排隊中較新的推薦取代較舊的，再決定要不要做。

2026-12-08（code review 第一輪，6aa0ecb..8bbff74，Verdict: Ready）：

- S1／SP1（P2）同一個請求在下一個事件前重複送達時，`take_session` 找不到第二個結果的請求，丟 `logic_error`，開發板程式終止。A1（P2）server 重啟後用到同一個 request_id 時，舊 session 的確認結果帶了新的 session。兩個改同一處：照 decision_core.h 的約定記住核心實際接受的請求（推薦是最後交給核心的那個；確認只有更大的 request_id 會取代等待中的，等待中的已經該回時先回它），結果帶那個請求的 session，不再丟例外。df0be5f
- A2（P2）假 server 的 stdin 讀不了（例如只開了寫）時每次 poll 都再讀、再印，1 秒 55 萬行。改成印一次就不再讀指令。57c8b66
- S2（P3）poll 的 fd 個數寫死，改用 `std::size(ready)`；S3（P3）假 server 印的訊息名稱寫死字串，改用 `to_string(AckType)`（G-3）。361e8f8
- SP2（P3）manual-tests 2.3～2.5 的紀錄早於 ack 的修正：在 361e8f8 重跑，記在紀錄表。
- SP3（P3）S9 的決定沒寫進 issue：記在上面。

實作紀錄：

- 驗證：pc-debug、pc-release ctest 全過；h1v1 交叉編譯＋qemu 跑 dev_board_tests 全過（df0be5f）。
- 變異測試留下的等價變異：`wire.cpp` 讀 optional i32 時 u32 → i32 的兩種寫法（經 i64 或直接轉型），GCC 定義 u32 → i32 是取模，找不到輸入分得出來。

2026-12-09（code review 第二輪，8bbff74..99b6837，Verdict: Ready；第三輪，99b6837..7d0aac6，Verdict: Ready，零個 finding）：

- R2-A1（P2）／R2-SP1（P3）等待中的確認可能在 `on_check_request` 裡、核心已經不理新的（request_id 相同）之後才收滿：新的確認只回了 ack 沒有結果，link 也以為核心在等新的，之後的確認結果帶錯 session。改成確認請求交給核心前先 `on_tick(now)`，該回的先回，之後同一刻核心只照 request_id 決定收不收，link 照同一條規則記。7d0aac6
- R2-S1（P2）補測試：server 重啟後推薦的 request_id 比較小，結果帶新的 session。7d0aac6
- R2-S2（P3）`check_` 改成 `std::optional<Asked>`（B-4）。7d0aac6
- R2-S3（P3）link 照抄核心收確認的規則（`!check_ || request_id > check_->request_id`，decision_core.cpp:410），規則改了要兩邊一起改。使用者決定 O1：保持照抄，註解寫依據是 decision_core.h。理由：規則是 spec 定的、很少變，兩邊不一致時現有測試和變異測試抓得到；讓核心回報收了哪個請求（O2）要為唯一的呼叫端加公開介面（A-3、A-8）。改核心收確認的規則時要一起改 `BoardLink::FeedRequest`。
- 7d0aac6 的副作用（後續 QA 看到）：資料狀態不是 ok 時，每個確認請求多送一則 `agl=null` 的 height（多的那次時間前進回的）。M2 spec「height」：核心回一個高度就送一個，不另外限速，所以照送。
- 後續 QA 也看到（不是這次的改動造成的）：MAVLink 斷掉時幀在等內插，height 最多停約 170 ms，低於 §9.2 的 10 Hz。

2026-12-09（關閉）：Merged in https://github.com/i0cRAY/dev_board/pull/20. merge 後的 main（441bcf0）跟 PR 的 head（ce33766）是同一棵樹，`h1v1`＋qemu 在 7d0aac6 跑過（之後只改文件）：`Status: SUCCESS!`。
