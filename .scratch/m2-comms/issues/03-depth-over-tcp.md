# 03: TCP 深度

Status: ready-for-agent
Closed: 2026-12-08
Blocked by: 02

**What to build:** 回放程式送平地 3 m 的深度幀，開發板連上去收；假 server 看到 heartbeat 的 `fps` 約 30、`state` 變成 `no_px4`。拔掉或重啟任一邊都會自動恢復，處理慢時只處理最新一幀（§4）。

**Seams:** 開發板端 `link`（M2 spec 的 Testing Decisions，唯一的接縫）

- [x] 開發板端 `link` 收 TCP 位元組：20 bytes 表頭一欄一欄讀，切出幀；一次收到好幾幀只把最新一幀交給核心；`payload_size` 跟 `width × height × 2` 對不上要求斷線重連；斷線、重連成功也是輸入
- [x] `fps`：最近 1 秒從 TCP 切出的幀數，被丟掉的舊幀也算
- [x] 測試（深度用合成深度包成 TCP 幀）：表頭切在任意位置、一次好幾幀、`payload_size` 錯亂、`fps`、只有深度時 `state` 是 `no_px4`
- [x] 開發板程式：主動連，`connect` 1 秒、`recv` 3 秒逾時，斷線每 1 秒重連（§4）
- [x] 回放程式：TCP server，收到新連線就關掉舊的，送出端只留最新一幀、`TCP_NODELAY`；先有平地 3 m 場景
- [x] 手動：重啟回放程式、重啟開發板都會自動重連，回放程式只剩一條連線
- [x] `pc-debug`、`pc-release`、`h1v1`＋qemu 測試通過

## Comments

2026-12-08（使用者決定：表頭對得上、但尺寸跟設定檔不同）：

- §4 只寫了 `payload_size` 跟 `width × height × 2` 對不上要斷線重連。表頭自己對得上、但寬高跟 `camera.depth` 不同（例如 320×240、`payload_size` 153600）spec 沒寫。
- 決定 O1：當成資料錯亂，讀完表頭就斷線重連，跟 `payload_size` 對不上一樣。理由：不用先緩衝一個可能很大的 payload（寬高最大 65535），H1V1 記憶體不會爆。代價：從 heartbeat 只看得到 `no_depth`，原因要看開發板程式印出的訊息，所以收到的和設定檔的尺寸都要印。

2026-12-08（實作，分支 `feat/m2-03-depth-over-tcp`）：

- 驗證：
  - `pc-debug`、`pc-release` ctest 在 b317029 全過。
  - `h1v1` 用 qemu 在 4a8801a 全過，之後沒有改 `src/core` 的程式。
  - manual-tests 跑了兩次，都記在紀錄表：2.14 的重連部分在 e03c0d1 跑；2.14a～2.14d（印訊息）在 b317029 跑。
  - QA 跑了五輪，最後一輪（b317029）全部通過。中間失敗的都修掉了：X1 → 6f9aee8、S13 → 9155d61、N1 → 2e48fca。
- 實作時的解讀（spec 沒寫到的細節）：
  - heartbeat 的 `timestamp` 用最後切出的那一幀的 sim time。
  - `fps` 只算最近 1 秒的幀：剛好 1000 ms 前的不算，999 ms 前的算。
  - 回放程式的 sim time 從啟動開始算（毫秒）。幀照 30 FPS 的時間表排，落後超過一幀就從現在重新排，不補送。
  - 表頭錯亂之後，同一條連線後面的位元組都不收，要等重連成功或斷線才從頭切。
  - 開發板程式印失敗訊息：同一段失敗裡，同一種原因只印一次，表頭的尺寸印出來但不算進「印過沒」。切出完整的一幀才算恢復，這時印一次 `connected`。
- Review：
  - 第一輪（8886635..9155d61）：Ready。
    - 修掉的：S4、S1、S2 → ee3d763；S5 → 4a8801a；A1 → 6d3ee32。
    - S3（2^63 的測試）：821da14 的說法錯了，之後在 98423c9、a993255 改成驗得出往前走還是倒退。
  - 複審四輪：
    - 9155d61..821da14：Ready。A1 → 2e48fca，A2 → 98423c9，兩個 Standards P3 → 042ce20。
    - 821da14..042ce20：Ready。A1 → a770360，兩個 Standards P3 → a770360、a993255。
    - 042ce20..a993255：Ready。A1 和 Standards P3 → 349c8e3，Standards P2 等使用者決定。
    - a993255..349c8e3：Ready。被 validator 駁回的那一項（表頭分兩段送到）是這條分支自己的問題，照樣在 b317029 修掉。
  - 349c8e3..b317029：Ready，只有一個 P3，等使用者決定。

2026-12-08（使用者決定 review 的四項）：

- 斷線後什麼時候重連（第一輪 Spec P1，`src/dev_board/depth_connection.cpp` 的 `next_attempt_ = std::max(attempt_at_ + 1s, now)`）：決定 O1，維持「兩次 connect 至少隔 1 秒」。連很久才斷的連線馬上重連，連不上時仍是每 1 秒一次。§4「每 1 秒重連一次」照這個解讀。
- `fps` 超過 65535（第一輪 Spec P2，`src/link/board_link.cpp`）：決定 O1，維持夾在 65535，不繞回。暫定編碼的 `fps` 是 u16，之後跟 server 組定線上代碼時一起確認。
- 印訊息的規則沒有自動化測試（第三輪 Standards P2，`src/dev_board/depth_connection.cpp`）：決定 O1，接受。A-1 不讓測試連結 `src/dev_board`，E-4 不讓測試開 socket，所以改成寫進 manual-tests 2.14a～2.14d（917b462），改到這個檔就要重跑。
- `TcpOutcome` 幾乎是把 `depth::Reader::Read` 逐欄轉手（第五輪 Standards P3，`src/link/board_link.h`）：決定 O1，接受。A-3 不讓內部的 `Reader` 外露，目前只有兩份。

2026-12-08（關閉）：Merged in https://github.com/i0cRAY/dev_board/pull/17. 關閉前在 merge 後的 main（808462e）補跑 `h1v1`＋qemu：235 個測試案例全過（PR 裡的 h1v1 是 4a8801a 跑的，之後 `link` 又改過）。
