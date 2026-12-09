# 09: M2 驗收

Status: ready-for-human
Blocked by: 06, 07, 08

**What to build:** 照 manual-tests 的 M2 一節完整跑一次，結果記在紀錄表，roadmap 的 M2 照實際結果勾選。

- [x] manual-tests 2.1～2.21 全部跑過，紀錄表有日期、版本、結果
- [x] roadmap M2 的清單和完成標準照實際結果勾選
- [ ] 把假 server 給 server 組看 §9.1 的行為（暫定編碼不當成格式提案）

## Comments

### 2026-12-09：驗收跑完，剩第 3 項要人做

- Claude 在 `5628dc4`（main，`git status` 乾淨）一次跑完 manual-tests 2.1～2.32（不只 2.1～2.21，2.22～2.32 是 M2 05～08 加的），全部通過，結果在 manual-tests 的紀錄表最後一列。跟前面各 ticket 的紀錄不同的是：這次是同一個 commit 一次跑完，不是各 ticket 分開跑。
- roadmap M2 的 12 項都勾了。「UDP＋二進位」那項只勾行為，條文標明位元組排列仍是暫定版（§9.1）。
- 這次沒有 QA 子代理獨立重跑：驗收本身就是把清單跑一遍，前面各 ticket 的 QA 已經獨立跑過 2.1～2.32 裡各自的部分。
- 沒測：收幀途中重啟 server（spec §12 的已知限制）。
- 第 3 項「把假 server 給 server 組看 §9.1 的行為」是跟別人談，Claude 不能做，所以這張 ticket 維持 `ready-for-human`、不加 `Closed:`。給他們看的時候：`build/pc-debug/fake_server config/dev_board.json <檔案>` 會把收到的每則訊息解碼後印出來，同樣內容寫進檔案；他們要對的是 §9.1／§9.2 的行為（ack、重送、`session_id`、去重、結果快取），不是位元組排列（暫定編碼不當成格式提案，編號和位元組排列等他們定，只改編碼那一個檔和 §9.2）。
