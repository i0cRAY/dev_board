# M2 通訊：TCP 深度、MAVLink、server 的 UDP、回放程式、假 server

Category: enhancement

> `§` 指 [dev_board_spec.md](../../dev_board_spec.md)，Q1～Q8 是 2026-12-07 的討論決定（列在「Implementation Decisions」）。這份 spec 跟 dev_board_spec.md 不同的地方以這份為準，但兩份都已經改成一致。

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

通訊協定的純邏輯（TCP 幀表頭、server 訊息的編碼、ack／重送／去重／結果快取）放在新的 `src/link`。它跟核心一樣不碰 socket、不讀時鐘，可以在 ctest 裡測。socket 留在各支程式裡，照 [docs/manual-tests.md](../../docs/manual-tests.md) 的 M2 一節手動驗。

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
12. 身為開發者，我要回放程式執行中能停掉、恢復深度或 MAVLink，調 FPS 和時間偏移，這樣能重現資料中斷和時間對不上。
13. 身為開發者，我要假 server 能故意讓某一則掉包、模擬重啟，這樣能驗重送和 session。
14. 身為開發者，我要假 server 把收到的結果寫成檔案，這樣 PC 和 H1V1 的結果可以逐筆比對（M5）。
15. 身為開發者，我要開發板在 PC 上能把收到的資料錄下來，回放程式能原樣播回去，這樣 M3 在 Gazebo 那台錄的場景可以帶回自己的電腦除錯。

## Implementation Decisions

### 討論決定（2026-12-07）

| 題號 | 決定 |
| ---- | ---- |
| Q1 | UDP 的行為（ack、重送、去重、`session_id`、結果快取、heartbeat）照 §9.1 先做；位元組排列先用暫定版，集中在一個編碼檔。暫定版只在開發板自己的程式之間用，不提給 server 組（編號由他們定） |
| Q2 | 單執行緒 poll，同時等 TCP、MAVLink、server 的 UDP 和計時器；TCP 每次把收得到的讀完，只留最新一幀。H1V1 實測推薦超過 300 ms 才改成多執行緒 |
| Q3 | 錄檔由開發板程式在 PC 上錄：餵進核心的事件（深度幀、姿態、位置、推薦和確認請求）和本機收到的時間；H1V1 上不錄（rootfs 是 ramdisk）。判斷結果由假 server 記 |
| Q4 | 回放程式用 `src/synthetic` 內建具名場景，對應 manual-tests 的每一項；命令列調 FPS、MAVLink 時間偏移；執行中按鍵停掉或恢復深度、MAVLink；也能播 Q3 的錄檔 |
| Q5 | server 在確認收幀的 1.5 秒內重啟時，新的確認會被核心忽略（M1 05 的 AD1）：接受，記在 §12，核心不改 |
| Q6 | 新增 `src/link`（純邏輯，ctest 測）；socket 和 poll 迴圈放在各支程式，手動驗。CODING_STANDARDS A-1 已更新 |
| Q7 | 假 server 是互動式指令列：推薦、換一個、確認、讓下一則掉包、重啟（換 `session_id`、`seq` 和 `request_id` 從頭開始）；收到的訊息解碼後印一行並寫檔，height／heartbeat 預設只印摘要 |
| Q8 | MAVLink 只收不送。PX4 onboard 模式預設 `ATTITUDE` 100 Hz、`LOCAL_POSITION_NED` 30 Hz（已查 PX4 main 原始碼），不用送 `MAV_CMD_SET_MESSAGE_INTERVAL`。HIL 時開發板收 PX4 另開、直接送到 H1V1 的 onboard instance（§4，待 PX4 組確認） |

### 模組

- **`src/link`**：依賴 `core`（編碼要用核心的結果型別），不依賴第三方函式庫以外的東西。
  - TCP 幀：20 bytes 表頭一欄一欄讀寫（§4）；從位元組串流切出幀；`payload_size` 跟 `width × height × 2` 對不上回報資料錯亂（呼叫端斷線重連）。
  - server 訊息：每種訊息一個 struct（欄位照 §9.2），編碼、解碼各寫一次（G-3）；`CheckReason`、`SuggestReason`、`DataState` 和線上代碼的對應也在這裡，只有一份。
  - 開發板這一端的可靠傳輸：請求去重（`session_id`, `request_id`, `type`）、還在算只回 ack、已算完回 ack 並重送快取（最近 16 筆）、比目前最大小的 `request_id` 只回 ack、結果 300 ms 沒 ack 重送最多 3 次、`session_id` 換了清掉記錄和快取並停止重送、height／heartbeat 用 `seq` 去舊（§9.1）。時間由呼叫端傳進來。
  - server 那一端的可靠傳輸（假 server 用）：請求 300 ms 沒 ack 重送最多 3 次、新的同類指令停止重送舊的、收到結果回 ack、不是正在等的 `request_id` 照樣回 ack 但丟掉、`request_session_id` 不同就丟掉、ack 後 2.5 秒沒有結果用同一個 `request_id` 再送一次。
- **`src/dev_board`**：讀設定檔、開 socket、poll 迴圈、呼叫核心和 `link`。
  - 每 50 ms 呼叫一次 `on_tick`（核心要求至少每 `interpolation_max_ms` 一次）。
  - `height`：核心每產生一個高度就送。資料狀態不是 `ok` 時核心只在 tick 回空的高度，送出時限成 10 Hz。
  - `heartbeat`：1 Hz；`state` 用核心給的資料狀態，`fps` 是最近 1 秒收到的深度幀數（不論能不能用）。
  - MAVLink 用 c_library_v2 解析，只取 `ATTITUDE`、`LOCAL_POSITION_NED`，其他訊息忽略。
  - 錄檔開關只在命令列或設定檔打開時才寫。
- **`src/replay`**：TCP server（listen，收到新連線就關掉舊的，送出端只留最新一幀、`TCP_NODELAY`，§4）；用 UDP 送 MAVLink 到設定的 IP、port，`time_boot_ms` 跟深度幀的 sim time 同一個零點（可以加偏移）。
- **`src/fake_server`**：讀 stdin 指令，用 `link` 的 server 端可靠傳輸。
- **設定檔**：加上橋接程式的 IP、port；MAVLink 收的 port；server 的 IP、port；開發板收 server 的 port。預設全部 localhost，MAVLink 預設不用 14540，server 的 port 不用 4444（§13）。

### 暫定編碼（只在開發板自己的程式之間用）

- little-endian；開頭一個 `u8` 訊息種類，數字依 §9.2 表格的順序從 1 排，寫成具名常數並註明「暫定，等 server 組」
- 每種訊息固定長度；外層欄位照 §9.1（`session_id` u32、`seq` u32、`timestamp` u64）
- 整數用剛好夠的寬度（`request_id` u32、`frame_timestamp` u64），浮點數用 f32（座標、`agl`），`pixel_u`／`pixel_v` 用 i32
- 「沒有值」：整數欄位前面加一個 `u8` 旗標，浮點數用 NaN；`ok=false` 時位置欄位照送、填 NaN
- `reason`、`state`、`ack_type` 用 `u8`，數字照 enum 在 spec 裡的順序；`counts` 是固定陣列，每個原因一格，沒出現填 0（`drop_check` 送出時「只列出現過的」由解碼端看 0 判斷）
- server 組定出格式後：改編碼檔和 §9.2，`link` 的可靠傳輸、各支程式都不用改

## Testing Decisions

- **接縫**：
  1. `link` 的 TCP 幀切割：餵任意切開的位元組，看切出的幀和錯誤。
  2. `link` 的編碼：每種訊息編碼再解碼要一樣；「沒有值」、`ok=false`、`counts` 的邊界各一個案例；長度跟暫定表算的一樣。
  3. `link` 的兩端可靠傳輸：餵收到的訊息和「現在」，看要送出的訊息。照 §9.1 一條一條寫：重送同一個 `request_id`、`request_id` 變小、還在算時重送、算完後重送拿快取、第 17 筆擠掉第 1 筆、300 ms 重送 3 次後停、`session_id` 換了、`seq` 去舊只用在 height／heartbeat。
  - 判斷核心不動，M1 的測試照常要過。
- 測試不連網、不 sleep（E-4）：socket、poll 迴圈、回放程式、假 server 都照 manual-tests 的 M2 一節手動驗，結果記在那份文件的紀錄表。
- 期望值照 §9.1 和暫定編碼表手算（E-1）。

## Out of Scope

- server 組的正式格式（等他們定；只改編碼檔）
- 橋接程式和實跑 Gazebo、PX4（M3）
- H1V1 上執行、量效能（M5）
- server 重啟時清掉核心等待中的確認（Q5，接受為已知限制）
- 送 MAVLink 給 PX4（Q8）

## Further Notes

- 回放程式送 MAVLink 時，頻率模仿 PX4 onboard：`ATTITUDE` 100 Hz、`LOCAL_POSITION_NED` 30 Hz。
- M2 完成後，把假 server 和暫定編碼給 server 組參考行為（不是格式提案），roadmap §6 的風險表有寫。
