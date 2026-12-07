# 01: TCP 深度：回放程式送、開發板收

Status: ready-for-agent

**What to build:** 回放程式送一個內建的平地場景，開發板程式連上去收深度幀、餵給判斷核心；拔掉或重啟任一邊都會自動恢復，只留最新一幀。

**Seams:** 開發板端 `link`（M2 spec 的 Testing Decisions，唯一的接縫）

- [ ] `src/link` 建好（CMake、A-1 的相依方向）；開發板端 `link` 的骨架：TCP 位元組、時間前進進，要送的東西出；TCP 幀表頭一欄一欄讀（§4）
- [ ] 測試（透過開發板端 `link`）：表頭被切在任意位置、一次收到好幾幀只算最新一幀、`payload_size` 跟 `width × height × 2` 對不上要求斷線重連
- [ ] 開發板：主動連橋接程式，`connect` 1 秒、`recv` 3 秒逾時，斷線每 1 秒重連；每次把收得到的讀完，只把最新一幀交給核心（§4）
- [ ] 開發板改成單執行緒 poll 迴圈，每 50 ms 呼叫 `on_tick`
- [ ] 回放程式：TCP server、收到新連線就關掉舊的、送出端只留最新一幀、`TCP_NODELAY`；先有一個平地 3 m 場景
- [ ] 設定檔加上橋接程式的 IP、port，預設 localhost
- [ ] 手動：重啟回放程式、重啟開發板，都會自動重連，回放程式只剩一條連線
- [ ] README 的目錄和執行方式更新
- [ ] `pc-debug`、`pc-release`、`h1v1`＋qemu 測試通過

## Comments
