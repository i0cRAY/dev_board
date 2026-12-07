# 02: MAVLink：回放程式送、開發板收

Status: ready-for-agent
Blocked by: 01

**What to build:** 回放程式照 PX4 onboard 的頻率送 `ATTITUDE` 和 `LOCAL_POSITION_NED`，開發板收到後餵給核心，平地 3 m 時算得出 `agl`（先印在開發板的輸出，送給 server 在 03）。

**Seams:** 開發板端 `link`（M2 spec 的 Testing Decisions，唯一的接縫）

- [ ] 開發板端 `link` 收 MAVLink datagram：測試用 c_library_v2 編出的 `ATTITUDE`、`LOCAL_POSITION_NED` 加合成深度，算得出 `agl`
- [ ] 開發板綁設定檔的 MAVLink port（預設不是 14540，§4），只收不送；只取 `ATTITUDE`、`LOCAL_POSITION_NED`（含 vx、vy），其他忽略
- [ ] 回放程式送 `ATTITUDE` 100 Hz、`LOCAL_POSITION_NED` 30 Hz，`time_boot_ms` 跟深度幀的 sim time 同一個零點
- [ ] 平地 3 m 時 `agl` ≈ 3.0；7.5 m 時 ≈ 7.5
- [ ] 設定檔加上 MAVLink port
- [ ] `pc-debug`、`pc-release`、`h1v1`＋qemu 測試通過

## Comments
