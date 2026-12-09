# 08: 錄檔、播錄檔、離線回放

Status: ready-for-agent
Closed: 2026-12-09
Blocked by: 05

**What to build:** 開發板程式在 PC 上打開錄檔時，把交給開發板端 `link` 的每個輸入和本機時間寫成檔。回放程式能照原本的時間把深度和 MAVLink 播回去；離線回放不開 socket，照錄檔的時間把輸入餵回 `link`，每次印出一樣的結果。M3 在 Gazebo 那台錄的場景可以帶回自己的電腦除錯，M5 用離線回放逐筆比 PC 和 H1V1（Q10）。

**Seams:** 開發板端 `link`（M2 spec 的 Testing Decisions，唯一的接縫）

- [x] 錄檔記：TCP 收到的位元組、MAVLink datagram、server datagram、時間前進、斷線和重連，各帶「現在」；檔頭記格式版本；讀寫各一份
- [x] 開發板程式：命令列或設定檔打開才錄；H1V1 上不開（ramdisk）
- [x] 離線回放模式：讀錄檔依序餵給開發板端 `link`，把要送的 datagram 解碼後印出
- [x] 測試：錄檔寫入再讀出相同；同一份錄檔離線回放兩次，送出的 datagram 一模一樣
- [x] 回放程式播錄檔：TCP 位元組和 MAVLink 照原本的相對時間送，server datagram 不送
- [x] 手動：錄一段 3 m 平地（含一次推薦和確認），離線回放的結果跟當時假 server 收到的一樣；用回放程式播回去，`agl` 一致；manual-tests 的「打開回放紀錄」補上指令
- [x] `pc-debug`、`pc-release`、`h1v1`＋qemu 測試通過

## Comments

2026-12-09（實作完成，分支 `feat/m2-08-recording-and-offline-replay`，commits 08089a6、83c92a9、b96b6d9、49d7e96、2769951、7b76951、590f682、948b699、5d8d1ec；還沒合併，所以 checkbox 和 Status 等合併時再改）：

- 實作：`src/link/recording.*`（錄檔讀寫，格式見該標頭檔）、`src/link/offline_replay.*`、`BoardLink::record_to`（每個 `on_*` 輸入在處理前先寫檔，時間前進寫完 flush）、`src/link/describe.*`（訊息印成一行，從假 server 抽出來，離線回放的輸出跟假 server 的 log 逐行相同）、開發板程式 `--record <檔>`／`--replay-offline <檔>`、回放程式 `--play <檔>`（TCP 位元組切成一幀一幀、照原本的相對時間送，MAVLink 原樣送，server datagram 不送）。
- 設定只用命令列打開（issue 寫「命令列或設定檔」，選命令列）。H1V1 上不擋 `--record`，只在 README、manual-tests 註明不要在板子上加（使用者決定 O1：只靠文件）。
- 使用者決定（code review 第一輪）：
  - A1（P2）`--record` 指到已存在的一般檔案時拒絕（`refusing to overwrite`），要重錄先自己刪（O1）。理由：錄檔是追問題的唯一證據，不能重打一次指令就蓋掉。
  - A2（P2）錄檔格式版本 2：檔頭記設定檔 `camera.depth` 的寬高，離線回放和 `--play` 發現跟現在的設定檔不同就報錯（O1）。只擋尺寸，門檻改了擋不到。理由：尺寸不同時每一幀都被判成錯亂，輸出看起來合理其實整個是錯的，M5 逐筆比 PC 和 H1V1 會誤判成真的分歧。
  - 其餘 P3 全部接受不改（O1）：`FrameCutter`、`FrameServer::enqueue/drained` 沒有自動測試（回放程式依 spec 只手動驗）；`--play` 遇到錄檔裡錯亂的表頭會跳到錄的重連、不把錯亂位元組送上網（要看開發板怎麼處理用離線回放，manual-tests 2.26）；離線回放不理 Ctrl-C（只吃 CPU）；`from_code` 手寫一份成員清單（round-trip 測試會抓到漏的）。
- 使用者決定（覆審）：拒絕覆蓋和 `--play` 的尺寸檢查只手動測試（2.25），不加自動測試（O1）；拒絕覆蓋不是原子的（先檢查再開檔）、懸空 symlink 不會被拒絕，接受現狀（O1）。
- QA：兩輪都通過（獨立子代理，b96b6d9、590f682），沒有 fail。第一輪的兩個小問題已修：`--record` 開不了時錯誤訊息要有檔名、`--play` 被 Ctrl-C 中斷時印 `stopped` 不印 `finished`。
- Code review：第一輪（8dcc79e..49d7e96）Verdict: Ready，零個 P0／P1；兩個 P2 是 A-7（`play_recording` 63 行，已拆開）和「FrameCutter 重做切幀」（驗證後駁回：`depth::Reader` 只回最新一幀解碼後的資料，不能拿來切幀；表頭的讀取改共用 `read_depth_header`）。覆審（49d7e96..590f682）Verdict: Ready，零個 P0／P1，P3 已修（欄位位置取名字、舊版短檔頭報版本不對、測試註解和寫死的尺寸）。
- 變異測試：`recording.cpp`、`board_link.cpp` 的錄檔呼叫、`offline_replay.cpp`、`describe.cpp` 的變異全部讓測試變紅（變異測試補了 7 個測試）。沒跑的變異：拿掉 `kMaxInputBytes` 檢查（會讓測試去配置 4 GiB 記憶體，把機器弄掛）：該檢查由「長度 0xFFFFFFFF 丟 RecordingError」的測試保護，剛好等於上限和多 1 byte 的邊界沒測（要配置 64 MiB，不測）。
- 驗證：pc-debug、pc-release ctest 全過；h1v1 交叉編譯＋qemu 跑 dev_board_tests 全過（332 個測試案例）。manual-tests 2.22～2.26 通過，記在紀錄表。
- 沒要求但加了的小東西：`--play` 的 FrameServer 佇列模式（一幀都不丟，沒有連線時丟掉）；錄檔最後一個輸入寫到一半時回報 truncated（程式被殺掉）；`kMaxInputBytes` 64 MiB 上限擋壞檔的長度欄位；`--play` 播完（或被中斷）印一行摘要。

2026-12-09：Merged in https://github.com/i0cRAY/dev_board/pull/22（squash，`915b338`）。PR 的 pc-debug、pc-release 都過；h1v1＋qemu 是本機跑的（CI 沒有工具鏈）。
