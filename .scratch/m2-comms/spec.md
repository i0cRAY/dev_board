# M2 通訊：TCP 深度、MAVLink、server 的 UDP、回放程式、假 server

Status: ready-for-agent
Category: enhancement

> `§` 指 [dev_board_spec.md](../../dev_board_spec.md)，Q1～Q10 是 2026-12-07 的討論決定（列在「Implementation Decisions」）。這份 spec 跟 dev_board_spec.md 不同的地方以這份為準，但兩份都已經改成一致。

## Problem Statement

M1 的判斷核心只能在單元測試裡餵事件，開發板程式本身還收不到任何資料：`src/dev_board/main.cpp` 只會讀設定檔。要接上三個來源和一個去處：

- 橋接程式（或回放程式）用 TCP 送來的深度幀（§4）
- PX4 用 MAVLink 送來的姿態和位置（§4、§5）
- server 用 UDP 送來的按鈕請求，以及開發板要回給 server 的高度、結果、heartbeat、ack（§9）

H1V1 已經到手（2026-12-01），roadmap 的「T 當天 M1、M2 要完成」已經過了，M2 要盡快做完。另外有兩個外部的限制：

- server 組的二進位格式還沒定（§9.1），enum 編號和位元組排列由他們定
- server 的程式（`UnityID0515/xr-drone`）已經用掉 MAVLink 14540，給 Godot 的 UDP 4444 只服務一個 client（§4、§13）

## Solution

開發板程式變成一個單執行緒的 poll 迴圈：收 TCP 深度、收 MAVLink、收送 server 的 UDP，全部轉成事件餵給判斷核心，再把結果送給 server。

開發板程式拿掉 socket 之後的部分放在新的 `src/link`：收到什麼位元組、現在幾點 → 餵給核心什麼事件、要送出什麼。TCP 幀表頭、server 訊息的編碼、ack／重送／去重／結果快取、height 和 heartbeat 的時機都在裡面。它跟核心一樣不碰 socket、不讀時鐘，可以在 ctest 裡測。主程式只剩 socket 和 poll 迴圈，照 [docs/manual-tests.md](../../docs/manual-tests.md) 的 M2 一節手動驗。

另外做兩支 PC 上的工具：

- **回放程式**：當 TCP server 送深度，同時送 MAVLink。內容是內建的合成場景，或開發板錄下的檔案。
- **假 server**：互動式指令列，送按鈕請求、做 server 那一端的 ack 和重送，印出並記下收到的訊息。

## User Stories

### 連線

1. 身為開發者，我要開發板程式自己連上回放程式或橋接程式，斷線時每 1 秒重連，這樣拔線、重啟都不用手動處理。
2. 身為開發者，我要開發板只處理最新一幀，處理變慢時不會越積越晚。
3. 身為開發者，我要開發板收 MAVLink 的 port 從設定檔來，這樣同一台 PC 上不會跟 server 的 14540 搶。
4. 身為開發者，我要 IP、port 都在設定檔，這樣 PC 換到 H1V1 只改設定檔。

### 跟 server 之間

5. 身為 server 開發者，我要每秒收到一次 heartbeat（狀態和 FPS），這樣知道開發板還活著、資料正不正常。
6. 身為 server 開發者，我要持續收到 `agl`，量不到時收到「沒有值」，這樣 XR 可以顯示高度。
7. 身為 server 開發者，我要送出的請求馬上收到 ack，掉包時重送不會被算兩次，這樣按一次就是一次。
8. 身為 server 開發者，我要結果掉包時開發板會重送，同一個 `request_id` 再問一次會拿到同一個結果，這樣逾時後可以再取一次。
9. 身為 server 開發者，我要任何一邊重啟後訊息不會因為 `seq`、`request_id` 從頭開始而被丟掉。
10. 身為組員，我要格式定了之後只改一個編碼檔，這樣不用重寫重送和去重。

### 工具

11. 身為開發者，我要不用 Gazebo 和 PX4 就能跑 manual-tests 的 M2 一節，這樣在 PC 上就能驗完。
12. 身為開發者，我要回放程式執行中能停掉、恢復深度或 MAVLink，啟動時能指定 FPS 和 MAVLink 時間偏移，這樣能重現資料中斷和時間對不上。
13. 身為開發者，我要假 server 能故意讓某一則掉包或晚到、模擬重啟，這樣能驗重送、亂序和 session。
14. 身為開發者，我要假 server 把收到的結果寫成檔案，這樣 PC 和 H1V1 的結果可以逐筆比對（M5）。
15. 身為開發者，我要開發板在 PC 上能把收到的資料錄下來，回放程式能把深度和 MAVLink 播回去，這樣 M3 在 Gazebo 那台錄的場景可以帶回自己的電腦除錯。
16. 身為開發者，我要不開網路、照錄檔裡的時間把同一份錄檔重跑一次，每次得到一樣的結果，這樣能重現某一次推薦或確認，也能逐筆比 PC 和 H1V1（M5）。

## Implementation Decisions

### 討論決定（2026-12-07）

| 題號 | 決定 |
| ---- | ---- |
| Q1 | UDP 的行為（ack、重送、去重、`session_id`、結果快取、heartbeat）照 §9.1 先做；位元組排列先用暫定版，集中在一個編碼檔。暫定版只在開發板自己的程式之間用，不提給 server 組（編號由他們定） |
| Q2 | 單執行緒 poll，同時等 TCP、MAVLink、server 的 UDP 和計時器；TCP 每次把收得到的讀完，只留最新一幀。H1V1 實測推薦超過 300 ms 才改成多執行緒 |
| Q3 | 錄檔由開發板程式在 PC 上錄：餵進核心的事件（深度幀、姿態、位置、推薦和確認請求）和本機收到的時間；H1V1 上不錄（rootfs 是 ramdisk）。判斷結果由假 server 記。實作上錄開發板端 `link` 的每個輸入（見 Q10） |
| Q4 | 回放程式用 `src/synthetic` 內建具名場景，對應 manual-tests 的每一項；命令列調 FPS、MAVLink 時間偏移；執行中按鍵停掉或恢復深度、MAVLink；也能播 Q3 的錄檔 |
| Q5 | server 在確認收幀的 1.5 秒內重啟時，新的確認會被核心忽略（M1 05 的 AD1）：接受，記在 §12，核心不改 |
| Q6 | 新增 `src/link`（純邏輯，ctest 測）；socket 和 poll 迴圈放在各支程式，手動驗。CODING_STANDARDS A-1 已更新 |
| Q7 | 假 server 是互動式指令列：推薦、換一個、確認、讓下一則掉包、讓下一則晚 N ms 到（manual-tests 2.12）、重啟（換 `session_id`、`seq` 和 `request_id` 從頭開始）；收到的訊息解碼後印一行並寫檔，height／heartbeat 預設只印摘要 |
| Q8 | MAVLink 只收不送。PX4 onboard 模式預設 `ATTITUDE` 100 Hz、`LOCAL_POSITION_NED` 30 Hz（已查 PX4 main 原始碼），不用送 `MAV_CMD_SET_MESSAGE_INTERVAL`。HIL 時開發板收 PX4 另開、直接送到 H1V1 的 onboard instance（§4，待 PX4 組確認） |
| Q9 | 自動測試只用一個接縫：開發板這一端的 `link`（拿掉 socket 的開發板程式）。對手是假 server 用的 server 端 `link`，中間是測試可以掉包的記憶體通道（2026-12-07，to-spec 時確認） |
| Q10 | 加**離線回放**：開發板程式的一個模式，不開 socket，照錄檔裡的本機時間把每個輸入依序餵進開發板端 `link`，印出它要送的 datagram（解碼後）。完全可以重現，M5 用它逐筆比 PC 和 H1V1。走網路的回放程式照留，用在要看連線行為的時候（2026-12-07，to-spec 時確認） |

### 模組

- **`src/link`**：依賴 `core`（編碼要用核心的結果型別）和 c_library_v2，不碰 socket、不讀時鐘。
  - **開發板端**（測試接縫）：從 `Config` 和自己的 `session_id` 建立，內含一個 `DecisionCore`。介面是「事件進、要送出的東西出」：
    - 輸入：從 TCP 收到的位元組、一個 MAVLink datagram、一個 server datagram、時間前進，每個都帶本機單調時鐘的「現在」；TCP 斷線、重連成功也是輸入（重新切幀）
    - 輸出：要送給 server 的 datagram；TCP 資料錯亂要斷線重連的通知；要錄檔的事件（錄檔打開時）
    - TCP：20 bytes 表頭一欄一欄讀（§4），切出幀；`payload_size` 跟 `width × height × 2` 對不上就要求斷線重連。一次收到好幾幀時只把最新一幀交給核心
    - MAVLink：只取 `ATTITUDE`、`LOCAL_POSITION_NED`（含 vx、vy），轉成核心的事件，其他忽略
    - server 訊息：照下面的暫定編碼解碼、編碼；`CheckReason`、`SuggestReason`、`DataState` 和線上代碼的對應只有一份（G-3）
    - 可靠傳輸（§9.1）：請求馬上回 ack；（`session_id`, `request_id`, `type`）去重；還在算只回 ack；已算完回 ack 並重送快取（最近 16 筆）；比同類指令目前最大的還小的 `request_id` 只回 ack（已算完的照樣重送快取）；結果帶 `request_session_id`，300 ms 沒 ack 重送最多 3 次；`session_id` 換了清掉記錄和快取、停止重送；height／heartbeat 用 `seq` 去舊
    - `height`：核心回一個高度就送一個，不另外限速。資料正常時跟能用的幀一樣快；狀態不是 `ok` 時，tick、深度幀、內插的結果都會回 `agl` 沒有值的高度
    - `heartbeat`：1 Hz。`state` 取最近一次時間前進的結果：核心在狀態不是 `ok` 時一定回 `Height{null, state}`，沒回高度就是 `ok`（`decision_core.h` 的 `on_tick`）。`fps` 照 §9.2 字面：最近 1 秒從 TCP 切出來的幀數，一次收到好幾幀、被丟掉的舊幀也算
  - **server 端**（假 server 用，在測試裡當對手）：請求 300 ms 沒 ack 重送最多 3 次；新的同類指令停止重送舊的；收到結果回 ack；不是正在等的 `request_id` 照樣 ack 但丟掉；`request_session_id` 不同就丟掉；ack 後 2.5 秒沒有結果用同一個 `request_id` 再送一次。介面一樣是「事件進、datagram 出」，另外有送推薦、換一個、確認、重啟（換 `session_id`，`seq`、`request_id` 從頭開始）的指令
  - 錄檔：記開發板端 `link` 的每個輸入（TCP 收到的位元組、MAVLink datagram、server datagram、時間前進、斷線和重連）和它的「現在」。讀寫各一份，放在這裡（離線回放和回放程式都要讀）
- **`src/dev_board`**：讀設定檔、開 socket、poll 迴圈；把收到的東西交給開發板端 `link`，把它要送的送出去。每 50 ms 呼叫一次時間前進（核心要求至少每 `interpolation_max_ms` 一次）。TCP 的 `connect` 1 秒、`recv` 3 秒逾時、斷線每 1 秒重連（§4）也在這裡。錄檔打開時把交給 `link` 的每個輸入寫檔。
  - 離線回放模式（Q10）：不開 socket，讀錄檔依序餵給開發板端 `link`，把它要送的 datagram 解碼後印出；同一份錄檔每次印出的都一樣
- **`src/replay`**：TCP server（listen，收到新連線就關掉舊的，送出端只留最新一幀、`TCP_NODELAY`，§4）；用 UDP 送 MAVLink 到設定的 IP、port，`time_boot_ms` 跟深度幀的 sim time 同一個零點（可以加偏移）。
- **`src/fake_server`**：讀 stdin 指令，用 server 端 `link`；收到的訊息解碼後印一行並寫檔。`drop` 讓下一則要送的不送；`delay <ms>` 讓下一則晚 N ms 才送（其他照常送），用來做「15 的重送晚到」。
- **`src/replay`** 播錄檔時，從錄檔裡取出 TCP 位元組和 MAVLink datagram 照原本的相對時間送；server datagram 不送（按鈕由假 server 重按）。
- **設定檔**：加上橋接程式的 IP、port；MAVLink 收的 port；server 的 IP、port；開發板收 server 的 port。預設全部 localhost，MAVLink 預設不用 14540，server 的 port 不用 4444（§13）。

### 暫定編碼（只在開發板自己的程式之間用）

- **契約**：開發板 ↔ server 的格式由 server 組擁有（§9.1）。在他們定出來之前，契約是這一節的暫定表，由開發板擁有，只有 `link` 的編碼一份實作，開發板端和假 server 共用，所以兩邊不會對不上。server 組定了之後，契約換成他們的格式：要一份他們產生的位元組範例（每種訊息至少一則，含「沒有值」和 `ok=false`），放進測試當成固定資料，開發板端解得出來、編出來的跟範例一樣

- little-endian；開頭一個 `u8` 訊息種類，數字依 §9.2 表格的順序從 1 排，寫成具名常數並註明「暫定，等 server 組」
- 每種訊息固定長度；外層欄位照 §9.1（`session_id` u32、`seq` u32、`timestamp` u64）
- 整數用剛好夠的寬度（`request_id` u32、`frame_timestamp` u64、`pixel_u`／`pixel_v` i32），浮點數用 f32（座標、`agl`）
- 「沒有值」：整數欄位前面加一個 `u8` 旗標，浮點數用 NaN；`ok=false` 時位置欄位照送，浮點數填 NaN、`pixel_u`／`pixel_v` 的旗標設成沒有值
- `reason`、`state`、`ack_type` 用 `u8`，數字照 `decision_core.h` 裡 enum 的宣告順序（`CheckReason` 是 §7 平手的順序，`SuggestReason` 是 §9.2 的順序）從 0 排；`counts` 是固定陣列，每個原因一格，沒出現填 0（`drop_check` 送出時「只列出現過的」由解碼端看 0 判斷）
- server 組定出格式後：改編碼檔和 §9.2，`link` 的可靠傳輸、各支程式都不用改

## Testing Decisions

- 好的測試只看外部行為：餵收到的位元組和「現在」，看送出的 datagram 和解碼後的內容。不測切幀的中間狀態、快取的資料結構這些內部東西（E-3），這樣重構 `link` 不用改測試。
- **接縫**（使用者 2026-12-07 同意，只有一個）：**開發板端 `link`**。
  - 對手是 server 端 `link`，中間是記憶體通道，測試可以讓指定的一則掉包、延遲、重複、對調順序。
  - 深度用 M1 的合成深度（`src/synthetic`）產生幀，再用 TCP 表頭包起來，可以任意切開餵進去；MAVLink 用 c_library_v2 編出 datagram。
  - server 端 `link` 的行為也透過這些測試驗（它是對手），不另外開接縫。
- **要測的行為**（期望值照 §4、§9.1 和暫定編碼表手算，E-1）：
  - 切幀：表頭切在任意位置、一次好幾幀只算最新一幀、`payload_size` 對不上要求斷線重連
  - 每種訊息走一次：height（有值、沒有值）、heartbeat（`no_depth`、`no_px4`、`ok`，`timestamp` 沒有值）、推薦找到和找不到、確認合格和不合格（`counts` 的邊界）
  - 可靠傳輸照 §9.1 一條一條：請求掉包重送、ack 掉包重送不重算、還在算時重送只回 ack、算完後重送拿快取、第 17 筆擠掉第 1 筆、`request_id` 變小、結果 300 ms 重送 3 次後停、`request_session_id` 不同被丟掉、任一邊重啟（`session_id` 換了、`seq` 從頭開始）訊息不被丟掉、`seq` 去舊只用在 height／heartbeat、ack 後 2.5 秒沒結果再取一次
  - height 跟著核心的高度送、heartbeat 1 Hz 且 `state` 跟核心一致、`fps` 含被丟掉的舊幀
  - 錄檔寫入再讀出相同；同一份錄檔離線回放兩次，送出的 datagram 一模一樣
- 不連網、不 sleep（E-4），時間用 `Now{} + milliseconds(...)`。socket、poll 迴圈、回放程式、假 server 的指令列照 manual-tests 的 M2 一節手動驗，結果記在紀錄表。
- **先例**：`tests/test_stale_data.cpp`、`tests/test_drop_check.cpp`（用事件和指定的時間驅動 `DecisionCore`、合成深度產生幀）；`tests/test_support.h`。
- `pc-debug`、`pc-release`、`h1v1`＋qemu 都要過；M1 的測試照常要過。

## Out of Scope

- server 組的正式格式（等他們定；只改編碼檔）
- 橋接程式和實跑 Gazebo、PX4（M3）
- H1V1 上執行、量效能（M5）
- server 重啟時清掉核心等待中的確認（Q5，接受為已知限制）
- 送 MAVLink 給 PX4（Q8）

## Further Notes

- 回放程式送 MAVLink 時，頻率模仿 PX4 onboard：`ATTITUDE` 100 Hz、`LOCAL_POSITION_NED` 30 Hz。
- M2 完成後，把假 server 給 server 組看 §9.1 的行為（ack、重送、逾時）；暫定編碼不當成格式提案（Q1），格式照他們的定。
