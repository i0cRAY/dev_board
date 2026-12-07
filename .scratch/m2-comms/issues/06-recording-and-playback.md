# 06: 錄檔、播錄檔、離線回放

Status: ready-for-agent
Blocked by: 04

**What to build:** 開發板程式在 PC 上打開錄檔時，把交給開發板端 `link` 的每個輸入（TCP 位元組、MAVLink datagram、server datagram、時間前進、斷線和重連）和本機時間寫成一個檔。回放程式能照原本的時間間隔把深度和 MAVLink 播回去；**離線回放**不開 socket，照錄檔的時間把輸入餵回 `link`，每次印出一樣的結果。M3 在 Gazebo 那台錄的場景可以帶回自己的電腦除錯，M5 用離線回放逐筆比 PC 和 H1V1。

**Seams:** 開發板端 `link`（M2 spec 的 Testing Decisions，唯一的接縫）

- [ ] 開發板：命令列或設定檔打開才錄；H1V1 上不開（ramdisk）
- [ ] 錄檔格式：讀寫各一份，測試寫入再讀出相同；檔頭記格式版本
- [ ] 離線回放模式：同一份錄檔跑兩次，送出的 datagram 一模一樣（測試）；印出解碼後的結果
- [ ] 回放程式：播錄檔，深度、MAVLink 照原本的相對時間送；按鈕請求不送（由假 server 重按）
- [ ] 手動：錄一段 3 m 平地（含一次推薦和確認），離線回放的結果跟錄的時候假 server 收到的一樣；用回放程式播回去，`agl` 一致
- [ ] manual-tests 的「打開回放紀錄」補上實際指令
- [ ] `pc-debug`、`pc-release`、`h1v1`＋qemu 測試通過

## Comments
