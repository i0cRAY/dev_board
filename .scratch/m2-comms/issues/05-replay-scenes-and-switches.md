# 05: 回放程式的場景和開關

Status: ready-for-agent
Blocked by: 02

**What to build:** 回放程式可以選 manual-tests 用到的每一個場景，執行中能停掉、恢復深度或 MAVLink，命令列調 FPS 和 MAVLink 時間偏移，讓 M2 的異常和回放場景都能在網路上複驗（manual-tests 2.6～2.11、2.15～2.21）。

**Seams:** 開發板端 `link`（M2 spec 的 Testing Decisions，唯一的接縫）

- [ ] 具名場景：平地 3 m、7.5 m；Z 內 2×2 格、一整排延伸到外圈外、4 個分開的格、整片 Z 改成 0；確認用的 10 幀序列 8 合格＋2 `hole`、7＋3 `hole`、4＋3 `hole`＋3 `slope`
- [ ] 命令列：FPS、MAVLink 時間偏移（例：＋2 秒）
- [ ] 執行中按鍵：停掉／恢復深度、停掉／恢復 MAVLink、只送深度不送 MAVLink
- [ ] 手動：manual-tests 2.6～2.11、2.15～2.21 通過，記在紀錄表
- [ ] manual-tests 的 M2 一節補上實際指令
- [ ] `pc-debug`、`pc-release`、`h1v1`＋qemu 測試通過

## Comments
