# 01: enum 和 spec 字串的對應只留一份

Status: ready-for-agent
Closed: 2026-12-07

**What to build:** `CheckReason`、`SuggestReason`、`DataState` 轉成 spec 字串（`no_depth`、`hole`…）的函式移到判斷核心並公開，測試改用它，不再各自寫 switch（CODING_STANDARDS G-3）。M2 的假 server 和開發板的 log 會用同一份。行為不變。

- [x] 核心的公開介面有三個 enum 轉 spec 字串的函式，switch 不寫 `default`（G-5），字串跟 spec §7、§8.6、§9.2 一致
- [x] 測試的輔助函式改用它，刪掉測試裡自己的對應
- [x] 單元測試：每個 enum 成員對到 spec 的字串（期望值照 spec 手寫，E-1）
- [x] `pc-debug`、`pc-release`、`h1v1`＋qemu 測試通過

## Comments

2026-12-07（review）：QA 通過；Standards、Spec、Adversarial 都沒有 findings。之後解碼線上代碼（02 起）要先擋掉不認得的代碼再轉成 enum，`to_string` 的 `"?"` 只是讓編譯器知道每條路都有回傳。

2026-12-07（關閉）：Merged in https://github.com/i0cRAY/dev_board/pull/15.
