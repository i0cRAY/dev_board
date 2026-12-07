# 04: MAVLink 和 height

Status: ready-for-agent
Blocked by: 03

**What to build:** 回放程式照 PX4 onboard 的頻率送姿態和位置，開發板只收；假 server 看到 heartbeat 變 `ok`，持續收到 `height`，平地 3 m 時 `agl` ≈ 3.0（manual-tests 2.2）。

**Seams:** 開發板端 `link`（M2 spec 的 Testing Decisions，唯一的接縫）

- [ ] 開發板端 `link` 收 MAVLink datagram：只取 `ATTITUDE`、`LOCAL_POSITION_NED`（含 vx、vy），其他忽略
- [ ] `height`：核心回一個就送一個；`agl` 沒有值時照送；暫定編碼加上 `height`
- [ ] 測試（MAVLink 用 c_library_v2 編）：3 m 平地 `agl` ≈ 3.0、`state` `ok`；量不到時 `agl` 沒有值；不認得的 MAVLink 訊息不影響結果
- [ ] 開發板程式：綁設定檔的 MAVLink port，只收不送；設定檔的 `mavlink_port` 預設改成 14541（14540 是 server 在用，§4）
- [ ] 回放程式：送 `ATTITUDE` 100 Hz、`LOCAL_POSITION_NED` 30 Hz，`time_boot_ms` 跟深度幀的 sim time 同一個零點
- [ ] 手動：manual-tests 2.2 通過，記在紀錄表
- [ ] `pc-debug`、`pc-release`、`h1v1`＋qemu 測試通過

## Comments
