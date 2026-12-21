# 全組提案（SPEC.md）跟開發板進度的衝突

> 整理日期：2026-12-21。
>
> - 對照的對象：組員黃書昱的提案「Project Proposal: SITL Drone Simulation」（SPEC.md），以及開發板的 [dev_board_spec.md](../dev_board_spec.md)（`§`）、[roadmap.md](../roadmap.md)、`config/dev_board.json`。
> - 開發板在提案裡只負責 CV 部分（投放區判斷）。NPU 地圖搜尋導航不是開發板的工作。
> - 演算法本身（§5～§8）跟提案沒有衝突：提案只寫了「要做 CV 輔助投放」，細節還列在它的 Unresolved questions。衝突集中在「東西跑在哪裡、資料怎麼傳」。
> - 下面照影響大小排，也是建議的處理順序：先問第 1 點（它決定 `server_host`、MAVLink port，以及 M5 量效能時要不要把 server 一起開著），再跟提案作者確認第 2、3 點，第 4 點跟 server 組一起問（S6、§13），第 5 點自己改用詞。
> - 每點最後的「待辦」完成一項勾一項，括號寫日期和結論。問題的回答也記在括號裡，會改到 spec 的要同步改。

## 會影響程式或設定的衝突

### 1. C++ server 放在 H1V1 上

- **提案**：Command API Server（MAVSDK＋UDP）跑在 NT98690 上，跟 NPU、CV 模組放同一塊板子。Workflow 第 2 步是把交叉編譯好的程式放進 SD 卡、在板上執行 server。
- **開發板現況**：server 是另一台電腦上的程式（server 組的 devcontainer）。開發板用 UDP 連過去，設定檔的 `server_host` 暫時填 `127.0.0.1`（S1）。
- **會出的問題**：
  - **MAVLink port 撞號**：server 搬到板上後，它用 MAVSDK 綁 `udpin://0.0.0.0:14540` 就是綁在 H1V1 上。spec §4 原本建議 PX4 下 `mavlink start ... -o 14540 -t 192.168.0.3`，等於也把開發板的資料送進 H1V1 的 14540。同一台機器的同一個 UDP port 只能給一支程式收，兩邊會搶。
    - **已處理（2026-12-21）**：spec §4、§13 和 discussion.md P4 的指令改成 `-o 14541`，跟設定檔的 `mavlink_port` 一致。server 綁 14540、開發板綁 14541，各收各的：


      | 給誰             | PX4 指令                                                               | H1V1 上誰收     |
      | ------------------ | ------------------------------------------------------------------------ | ----------------- |
      | server（MAVSDK） | PX4 原本的 instance，`-t` 從 localhost 改成 `192.168.0.3`，`-o 14540`  | server 綁 14540 |
      | 開發板           | `mavlink start -u 14581 -o 14541 -t 192.168.0.3 -m onboard -r 4000000` | 開發板綁 14541  |
    - 開發板程式在 PC 上跑時，本來就要避開 server 的 14540，也是用 14541。
    - **改 port 解決不了的**：

      - server 上板的話，PX4 給 server 的那個 instance 預設只送到 localhost（跑 PX4 的 PC），要把 `-t` 改成 H1V1 的 IP，不然 server 收不到。這是 server 組和 PX4 組要改的，跟開發板的 port 無關。
      - `-u 14581` 是 PX4 那端綁的 port。只跑一台無人機時沒人用；Gazebo 同時跑第二台時 PX4 會給第二台用，要換一個。
  - **資源要共用**：H1V1 的 Linux 只有 384 MB、4 核 A73。§8.7「推薦 ≤ 1 秒」和「`height` ≥ 10 Hz」原本假設整塊板子給開發板程式用，現在要跟 MAVSDK、server、NPU 導航搶 CPU 和記憶體。M5 量效能時要把它們一起開著量才準。
  - **工具鏈**：MAVSDK 要能用課程工具鏈（GCC 10.4、glibc 2.35）交叉編譯，rootfs（ramdisk）也要放得下。這是 server 組的事，但做不到的話提案的架構就不成立。
  - **網路位址**：開發板 ↔ server 變成同一台機器，`server_host` 改成 `127.0.0.1`。Godot 改連 H1V1 的 IP（192.168.0.3），課程韌體的網段限制（筆電只有 Wi-Fi，跟 192.168.0.0/24 衝突）也會影響到 Godot 那台電腦。
- **待辦**：
  - [X]  spec §4、§13、discussion P4 的 PX4 指令改成 `-o 14541`（2026-12-21）
  - [X]  問：server 這學期確定要上 H1V1 嗎？還是先在 PC 上跑，上板列為目標？（2026-12-21：確定跑在 H1V1 上）
  - [ ]  問：上板的話，PX4 給 server 的 instance 誰負責改成送到 H1V1？開發板這邊用 14541，server 照舊用 14540，可以嗎？
  - [ ]  問：MAVSDK 有沒有試過用課程工具鏈交叉編譯？
  - [X]  server 確定上板的話：spec §9.1 寫明 server 跟開發板同一台、`server_host` 用 `127.0.0.1`；roadmap M5 量效能改成跟 server 一起開著量（2026-12-21：spec §2、§4、§9.1、§13，roadmap M5、§4、§6，discussion S1、P4，manual-tests M5）

### 2. CV 的資料來源和運算方式

- **提案**：
  - 「depth estimation and computer-vision models on the NT98690's CV module」
  - 架構圖畫 Gazebo 的 Map／Camera Feed 直接接到 CV
  - 依賴列了「Novatek NT98690 NPU and CV runtime libraries」
  - 3. On-Board Intelligence 寫「identify and align over target drop zones」
- **開發板現況**：
  - 深度來自 Gazebo 的深度相機，經橋接程式（別的組員寫）降採樣成 160×120 後走 TCP 傳過來，不是從 RGB 估深度（§4）
  - 只用 CPU 跑幾何規則（高度、坡度、高低落差），沒有模型，也沒用 CV 硬體模組（§2）
  - 判斷的是「地面能不能放」，不是偵測目標
- **會出的問題**：
  - 提案讀起來像要跑模型、用板上的 CV 硬體。照現在的寫法，驗收時可能會被問「CV module 用在哪」。
  - 架構圖少了橋接程式這一段（Gazebo 深度 topic → 橋接程式 → TCP → 開發板）。
- **待辦**：
  - [ ]  問：提案的 CV 部分能不能改成「深度相機＋幾何規則，跑在 CPU」？還是一定要用到模型或 CV 硬體？
  - [ ]  問：架構圖能不能補上橋接程式？

### 3. 推薦結果的送法

- **提案**：CV 持續送「real-time alignment guidance」給 operator。
- **開發板現況**：推薦和確認只有按鈕觸發才算（`suggest_request` §8.1、`check_request` §7）。持續推送的只有 `height`（≥ 10 Hz）和 `heartbeat`（1 Hz）。
- **待辦**：
  - [ ]  問：「real-time」是要一直推送推薦點，還是按了才算就可以？

### 4. 訊息格式只有 float

- **提案**：類別圖的 `Message::data()` 只回傳 `float*`，例子只有 `PositionVelocity`、`Attitude`、`VelocityBody`，投放相關的訊息還沒定（寫「extensible for ... CV guidance」）。
- **開發板現況**：要用 u32、u64 傳 `session_id`、`request_id`、`seq`、毫秒時間戳，也要有 null 的表示法。spec §13 已經列成待問題，提案沒有回答。
- 提案自己也承認 ID 寫死容易對不上（Drawbacks），還在 Unresolved questions 問要不要加版本欄位。可以一起提。
- **待辦**：
  - [ ]  跟 server 組問 §13「訊息編碼」那五題（編號分段、混用整數型別、null、固定長度、原因代碼由誰定）
  - [ ]  順便提：要不要加版本欄位（提案 Unresolved questions 的 Message Protocol Evolution）

## 用詞不一致，不影響程式

### 5. SITL／HILS 的意思不同

- **提案**：「H1V1 跑程式、接 PC 上的 SITL」仍然叫 SITL；HILS 指的是換成實體飛控，列在 Future possibilities。
- **開發板現況**：spec §1 和 roadmap 把同一件事叫 HIL。
- **建議**：對外報告和 spec 改成提案的說法，不然聽起來像這學期就要做 HILS。
- **待辦**：
  - [ ]  spec §1、roadmap 的「HIL」改成提案的說法（H1V1 接 SITL）

### 6. Gazebo 環境有兩套

- **提案**：Docker image `px4io/px4-sitl-gazebo`。
- **Gazebo 組的 repo**（rescue-drone-sim）：原生編譯的 PX4 main＋Gazebo Jetty，模型 `x500_rescue`（深度相機 hfov 60°）。
- **影響**：M6 要驗 G1、P1、G7（z-depth、時間零點、雜訊），結果跟版本有關。這是 server 組和 Gazebo 組之間要先統一的事，開發板只需要知道最後用哪一套。
- **待辦**：
  - [ ]  確認 M6 用哪一套環境（server 組和 Gazebo 組統一後告訴開發板）

## 一致、不用改的

- 離散動作要有 ack 和重送（提案 Edge Cases）：跟 §9.1 相符
- 斷線要進安全狀態（提案 Edge Cases）：開發板這邊是 heartbeat 3 秒沒收到，XR 顯示「開發板離線」（§9.2）
- Godot 播影片要另外接 GStreamer（GDExtension）：跟 §13 一致
- 投放由夾爪執行、operator 觸發，開發板只給建議：跟現有約定一致
- NPU 地圖搜尋導航不是開發板的工作。它要整張地圖，開發板只做局部判斷（§1），兩者不衝突
