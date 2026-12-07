# 03: TCP 深度

Status: ready-for-agent
Blocked by: 02

**What to build:** 回放程式送平地 3 m 的深度幀，開發板連上去收；假 server 看到 heartbeat 的 `fps` 約 30、`state` 變成 `no_px4`。拔掉或重啟任一邊都會自動恢復，處理慢時只處理最新一幀（§4）。

**Seams:** 開發板端 `link`（M2 spec 的 Testing Decisions，唯一的接縫）

- [ ] 開發板端 `link` 收 TCP 位元組：20 bytes 表頭一欄一欄讀，切出幀；一次收到好幾幀只把最新一幀交給核心；`payload_size` 跟 `width × height × 2` 對不上要求斷線重連；斷線、重連成功也是輸入
- [ ] `fps`：最近 1 秒從 TCP 切出的幀數，被丟掉的舊幀也算
- [ ] 測試（深度用合成深度包成 TCP 幀）：表頭切在任意位置、一次好幾幀、`payload_size` 錯亂、`fps`、只有深度時 `state` 是 `no_px4`
- [ ] 開發板程式：主動連，`connect` 1 秒、`recv` 3 秒逾時，斷線每 1 秒重連（§4）
- [ ] 回放程式：TCP server，收到新連線就關掉舊的，送出端只留最新一幀、`TCP_NODELAY`；先有平地 3 m 場景
- [ ] 手動：重啟回放程式、重啟開發板都會自動重連，回放程式只剩一條連線
- [ ] `pc-debug`、`pc-release`、`h1v1`＋qemu 測試通過

## Comments
