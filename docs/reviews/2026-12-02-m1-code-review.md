# Code Review for AI-Generated Code：整體架構與業務核心（M1）

> 審查日期：2026-12-02　審查對象：`main` @ `a24c5ad`（M1 演算法全部完成之後）
>
> 依據：[CODING_STANDARDS.md](../../CODING_STANDARDS.md)（條文編號）、[dev_board_spec.md](../../dev_board_spec.md)（`§`）、[.scratch/m1-algorithm/](../../.scratch/m1-algorithm/) 的 spec 和 issue 01～08

## 1. 範圍和方法

**範圍**：`src/`、`tests/`、`config/`、CMake，以整份程式對空樹做 review（不是只看某個 diff）。重點放在兩塊：

- **整體架構**：模組分層、相依方向、公開介面、`DecisionCore` 的結構
- **業務核心**：`src/core` 的 `decision_core`、`terrain`、`search`、`config`，也就是 spec 規則的實作

| 項目 | 行數 |
| ---- | ---- |
| `src/core`（業務核心） | 2,006 |
| `src/downsample`、`src/synthetic`、`src/dev_board` | 371 |
| `tests` | 4,914 |

**方法**：三個獨立的審查軸平行進行，各自用一個 AI reader，彼此看不到對方的結果。分開的原因是一份程式可能過了其中一軸、卻沒過另一軸（例如完全照標準寫，但實作錯規則）。

| 軸 | 問的問題 | 依據 |
| -- | -------- | ---- |
| Standards | 程式有沒有照專案的程式碼標準寫？ | CODING_STANDARDS.md、Fowler 壞味道（G-1） |
| Spec | 程式有沒有正確實作 spec？有沒有自己加規則（B-2）？ | dev_board_spec.md、issue 的驗收條件和 Comments |
| Adversarial | 什麼輸入會讓它在實際執行時出錯？ | 假設違反、組合失敗、濫用輸入 |

**證據等級**：每個發現都引用 `檔案:行號` 和該行原文。能執行的就實際執行：

- Spec 軸用 **mutation testing**：故意改壞程式，看測試抓不抓得到
- Adversarial 軸寫觸發程式，用 UBSan 編譯實際重現

**建置和測試基準**：Release 建置 0 個警告（`-Wall -Wextra -Wpedantic -Wshadow`），`ctest` 100% 通過（7.9 秒）。

**限制**：

- 依 `docs/agents/cross-model.json` 的設定是 `host-only`，沒有用其他廠牌的模型交叉審查。三軸的 reader 和驗證都是同一個模型家族（Claude）
- P2 的發現由主持人對照引用行和執行證據確認，沒有另開獨立的驗證 agent

**嚴重度**：

- **P0**：會讓系統壞掉、遺失資料、有安全漏洞
- **P1**：正常使用下行為錯誤
- **P2**：真的有問題，但影響範圍有限
- **P3**：小問題

## 2. 架構總覽

```mermaid
graph LR
  dev_board[src/dev_board 主程式] --> core[src/core]
  core --> downsample[src/downsample]
  synthetic[src/synthetic] --> downsample
  tests --> core & synthetic
```

架構面大致符合 A 節，下面是逐條確認的結果：

| 條文 | 結果 | 依據 |
| ---- | ---- | ---- |
| A-1 分層和相依方向 | ✅ 符合 | core 對 downsample 只用到 `kMaxFarM`；`dev_board` 不連結 `synthetic`；沒有循環 |
| A-2 核心不碰外界 | ✅ 符合 | core 沒有 socket、執行緒、時鐘、sleep；時間由 `Now` 參數傳入 |
| A-3 公開介面和內部分開 | ⚠️ 大致符合 | `terrain`、`search` 都有「不是公開介面」註解和子 namespace。但公開標頭 `decision_core.h:13` 前向宣告了 `terrain::Grid`，私有成員簽名也用到它（見 S-4） |
| A-4 事件驅動 | ✅ 符合 | `on_depth`／`on_attitude`／`on_position`／`on_tick`／`on_*_request` 都回傳 `Results`，沒有 callback |
| A-6 設定檔啟動時檢查 | ✅ 符合 | `ConfigError` 附欄位路徑 |
| A-7 檔案和函式大小〔新〕 | ❌ 有違反 | 見 S-1 |
| A-8 不做沒要求的抽象〔新〕 | ✅ 符合 | 沒有介面、虛擬函式、工廠或 M2 骨架 |
| G-2 Divergent Change | ⚠️ 要注意 | `decision_core.cpp` 713 行，同時有事件狀態機和幾何投影（見 S-4） |

**觀察**：

- `DecisionCore` 是唯一的進入點，所有狀態（PX4 緩衝、等待內插的幀、收幀中的確認、等待中的推薦、排除清單、sim time）都在它身上。
- 標頭註解把每個事件的時序約定寫得很完整，例如「等待中的確認已經該回時，先回舊的那一個」。這是 M2 網路層最需要的資訊。
- 代價是 `DecisionCore` 已經是 G-2 點名要注意的大類別。M2 再加功能前應該先拆。

## 3. 發現

### 3.1 Standards 軸

refactor check 沒有命中：沒有標成 `refactor:` 的 commit。

測試檢查沒有命中 Vacuous、Flaky 或 Mirror。抽查的期望值都是從 spec 手算的，符合 E-1：

- `test_drop_check.cpp:220` 的註解寫出 540／560 ms 內插出的速度 0.297／0.308
- 隨機測試用固定種子（`test_drop_check.cpp:543`），符合 E-4

**S-1〔P3，明確違反 A-7〕函式超過 60 行，也沒寫為什麼不拆**

- `src/core/terrain.cpp:188` `std::optional<CheckReason> evaluate(const Grid& grid, const Config& config, Zone zone) {`：145 行，§6.2 第 1～7 步和規則 A～D 全部在同一個函式裡
- `src/core/decision_core.cpp:163` `terrain::Grid DecisionCore::project(...)`：80 行
- `src/core/decision_core.cpp:341` `bool DecisionCore::resolve(Now now, Results& results) {`：65 行，內插、更新狀態、確認、排除都在裡面
- 測試檔超過 800 行：`test_drop_check.cpp` 1,021 行、`test_stale_data.cpp` 828 行

影響：人對照 spec 時，要一次讀完一段混了好幾條規則的程式，這正是 A-7 想避免的情況。
修法：`evaluate` 照 §6.2 的步驟拆成小函式（UNKNOWN 標記、基準面擬合、規則 A～D、無效比例），由 `evaluate` 依序呼叫。
備註：A-7 是〔新〕條文，M1 寫的時候還沒有這條。

**S-2〔P3，B-6／A-5〕容許誤差沒有名字**

- `src/core/terrain.cpp:137` `if (!(det > 1e-9 * cxx * cyy)) {`：數字沒有名字，也沒寫理由
- `src/core/terrain.cpp:71` `std::ceil(... - 1e-9) - 1.0`：`config.cpp:302` 已經有 `constexpr double kEpsilon = 1e-9;` 做同一件事

修法：改成具名的 `constexpr`，註解寫理由；共用的放在同一個地方。

**S-3〔P3，B-7〕單位後綴**

`src/core/terrain.h:34` `Grid(int x_begin, int x_end, int y_begin, int y_end, double cell_size);`：`cell_size`、`cell_size()`、`cell_size_` 都是公尺，名字少了 `_m`。

**S-4〔P3，判斷題：A-3、G-2〕公開標頭露出內部型別，`decision_core.cpp` 同時有兩種職責**

- `decision_core.h:13` `namespace terrain { class Grid; }`：私有成員 `project`、`check_frame` 的簽名用到 `terrain::Grid`
- `decision_core.cpp` 同時有兩類程式：
  - 事件狀態機：§5 等內插、§7 收幀、§8.1 等待推薦、§8.8 排除、sim time 倒退
  - 幾何投影：`Tilt`、`to_image`、`project`，屬於 §5 第 3～7 步和 §8.5

  改投影公式和改等待邏輯都要動同一個檔案。

修法：M2 開工前，把投影移到 `terrain` 或一個新的內部模組，`DecisionCore` 只留事件和狀態。

**S-5〔P3，判斷題〕重複的程式**

- 傾角門檻寫了 2 次：`decision_core.cpp:535`、`:590`，兩處都是 `if (tilt_of(attitude) > config_.limits.max_tilt_deg * kDegree) {`。可以抽成 `too_tilted(attitude)`
- 掃 Z 範圍的雙層迴圈在 `terrain.cpp` 裡有 5 份（`:174`、`:194`、`:208`、`:217`、`:322`），其中 `evaluate` 自己就掃了 4 次
- 失敗推薦的組法寫了 2 次：`decision_core.cpp:459`、`:528`

**S-6〔P3，判斷題：G-4〕Data Clumps**

格子矩形的 4 個參數 `x_begin, x_end, y_begin, y_end` 一直一起傳：

- `terrain.h:34`
- `search.cpp:11` 的 `all_have_points(grid, x0, x1, y0, y1)`

可以包成一個 `CellRange` 型別。

**S-7〔P3，A-5〕設定檢查的上限沒有名字**

例如 `config.cpp:147` `i.fx = s.positive("fx", 1e5);`，還有 `:196` 的 `10000`、`:224` 的 `100.0`、`:225` 的 `1000`。這些是合理性上限，不是要調的參數，但還是沒有名字的數字。比照已經有的 `kMaxLengthM` 具名即可。

**附註（G-3）**：enum 轉字串的對應目前只在 `tests/test_support.h:56–102` 有一份，`src` 裡還沒有，所以現在不算違反。M2 在 `src` 加 JSON 對應時，測試要改用那一份，不能留兩份。

### 3.2 Spec 軸

**結論**：沒有找到違反 spec 的行為，也沒有自己加的規則（B-2）。逐條核對過的項目見附錄 A。找到 2 個測試缺口，都用 mutation 確認過。

**P-1〔P2，E-2〕§6.2 第 7 步「Z 無效比例 > 10%」只測了不合格的那一邊**

- spec：「前面都通過，但 Z 的無效比例 > 10% → `invalid_depth`」
- 程式：`src/core/terrain.cpp:328` `if (invalid > e.max_zone_invalid_ratio * (valid + invalid)) {`
- mutation：把條件改成 `if (invalid > 0)`（Z 裡只要有一個無效像素就不合格），**ctest 照樣 100% 通過**。現有的案例只有 25% 和 100% 這兩種不合格的情況（`test_drop_check.cpp:406`、`:421`）
- 同一類缺口：§6.2 第 1 步單一細格「無效比例 > 50%」，把門檻改成 60% 也全部通過。唯一的案例是 30/49 ≈ 61%（`test_drop_check.cpp:885`）
- 影響：這條規則被改壞時沒有測試會失敗。M3 接上真的 Gazebo 後，反光和暗點會讓 drop_check 一直不合格，推薦也會把大部分位置判成 `invalid_depth`
- 修法：加一個「剛好合格」的案例：Z 裡一格把 24/49 個像素改成 0，預期 `ok`。這一格不是 UNKNOWN（24 ≤ 24.5），Z 的無效比例約 3%，一個案例就同時補上兩條門檻

**P-2〔P2，E-2〕§6.2 第 1 步「有效點 < 3」沒有測剛好 3 點的情況**

- spec：「每個細格：有效點 < 3 或無效比例 > 50% → 標成 UNKNOWN」
- 程式：`src/core/terrain.cpp:92` `return cell.valid < e.min_points_per_cell ||`
- mutation：改成 `< e.min_points_per_cell + 1`，**ctest 100% 通過**。`test_drop_check.cpp:900` 只測了 2 點
- 影響：門檻不小心變成 4 點也不會被抓到。8 m 高時每格只有約 4～9 點（§10），平地會被誤判成 `hole`
- 修法：沿用 10.5 m 的場景，每格只留 3 個有效點，預期 `ok`

**對照組**：其他 mutation 都會讓測試失敗，表示這套測試在大部分門檻上是有效的：

- 坡度門檻乘 2
- 規則 A 的門檻加一格
- 排除半徑乘 0.9
- 倒退的比較改成 `<`
- Z 無效比例門檻改成 30%
- 重新擬合改成 0 輪

### 3.3 Adversarial 軸

**擋得住的攻擊**（逐項確認過）：

- 姿態、位置是 NaN／inf 時整筆不收
- `Grid::find` 先用浮點數比範圍再轉 int（B-6）
- 極端但合法的設定（`cell_size_m=0.01`、`width_m=100`）下，格子索引最大約 9×10⁸，int 不會溢位
- 排除清單用 unsigned 相減，但 `added_ms` 一定不大於 `sim_time_ms_`，不會繞回
- request_id 變小和重送，照標頭註解處理

**A-1〔P2〕深度幀時間 ≥ 2⁶³ 時有 signed overflow（未定義行為）**

- `src/core/decision_core.cpp:294` `see_source_time(depth_time_, static_cast<std::int64_t>(frame.timestamp_ms));`
- `src/core/decision_core.cpp:476` `if (previous && time_ms <= *previous - kRollbackMs) {`
- 觸發：`timestamp_ms` 是 `uint64_t`，值在 [2⁶³, 2⁶³+1000) 時轉成 int64 會變成接近 `INT64_MIN` 的負數。這一幀先被當成 sim time 倒退，`roll_back` 把兩個來源的上一筆時間都設成這個負數。下一次再算 `*previous - 1000` 就會溢位
- **實際重現**：用 UBSan 編譯觸發程式，程式中止，訊息是 `decision_core.cpp:476:29: runtime error: signed integer overflow: -9223372036854775808 - 999`
- 影響：
  - `pc-debug` 會直接中止
  - H1V1 的 release build 不會中止，但數值繞回會多觸發一次倒退，清掉排除清單、PX4 緩衝和確認已收的幀
  - M2 解析封包時如果收到壞掉的時間戳就會走到這裡
- 修法（照 B-6「先比範圍再轉型」、C-1）：在 `on_depth` 入口用 uint64 檢查範圍，超出就丟 `std::invalid_argument`，並在標頭註解寫出來

**A-2〔P3〕核心不擋超出 `near_m`～`far_m` 的深度值**

- `src/core/decision_core.cpp:178` `if (mm == 0) {`：核心只把 0 當成無效
- 這符合 spec 的分工：§2 寫明「降採樣只在橋接程式做」，near／far 的檢查在那裡把值改成 0
- 但 B-3 把「超出 `near_m`～`far_m`」列為要明確處理的邊界情況。如果橋接程式和開發板的 near／far 設定不同，或 M2 收到 1～99 mm 的壞值，這些點會被當成有效點，例如 60 mm 的一整片會判成 `too_low`，而不是 `invalid_depth`
- 修法（選一個）：
  - 依 spec 的分工，在 `on_depth` 的標頭註解寫明「值的範圍是呼叫端（橋接程式）的責任」
  - 或在 `project` 裡把超出範圍的值算成無效，並補測試

**A-3〔P3，靠讀程式推論，沒有實際執行〕Gazebo 重置時，路上的舊 PX4 訊息會讓倒退觸發兩次**

- `src/core/decision_core.cpp:483` 的註解說「另一個來源的上一筆也改成這個時間：它接著送來的新時間軸不會再觸發一次」
- 觸發順序：
  1. 深度幀觸發倒退，`px4_time_` 設成新時間（例如 100）
  2. 一筆還在 UDP 路上的舊 PX4 訊息（50010）到了。它不算倒退，而且會把 `px4_time_` 拉回舊時間軸
  3. 下一筆新的 PX4 訊息（120）因此再觸發一次 `roll_back`
- 影響：暫時性的，多丟幾幀。剛好在這段時間收幀的 drop_check 比較容易拖到期限、回 `no_depth`
- 修法：倒退後先忽略比新時間大 1 秒以上的訊息，直到新時間軸確定；至少要把註解改成符合實際行為

## 4. 結論

| 軸 | P0 | P1 | P2 | P3 |
| -- | -- | -- | -- | -- |
| Standards | 0 | 0 | 0 | 7 |
| Spec | 0 | 0 | 2 | 0 |
| Adversarial | 0 | 0 | 1 | 2 |

**判定：Ready（沒有 P0、P1）**。M1 的業務核心照 spec 實作，門檻方向、原因的優先順序、座標系都核對過沒有錯；架構符合分層和「核心不碰外界」的原則。

**AI 產生的程式常見的問題，這次看到的狀況**：

| 常見問題 | 這份程式 |
| -------- | -------- |
| 自己加「合理但沒人要求」的規則（B-2） | 沒有發現。spec 沒寫清楚的地方都有 issue 的 Comments 可以對照 |
| 照實作寫測試，抓不到實作的錯（E-1） | 期望值是手算的。但 mutation 顯示有 2 條門檻只測了不合格的那一邊（P-1、P-2），改壞了測試也會過 |
| 函式又長、又混好幾件事（A-7） | 有。`evaluate` 145 行（S-1） |
| 沒考慮極端輸入 | 大部分擋住了，有一個 uint64→int64 的溢位（A-1） |

**建議處理順序**：

1. **M2 開工前**：補 P-1、P-2 的「剛好合格」測試；修 A-1 的時間範圍檢查
2. **M2 開工時**：拆 `evaluate`（S-1）；把投影從 `decision_core.cpp` 移出去（S-4），避免 M2 再往 `DecisionCore` 堆功能
3. **順手**：S-2、S-3、S-5、S-6、S-7 的命名和重複；A-2 寫進標頭註解；A-3 修正註解或行為

依 F-2，每個發現都要有結論（修掉、接受，或延後並記在 issue）。

## 附錄 A：核對過沒有問題的項目

**門檻和比較方向**（跟 spec 一致）：

- §6.2：`<D`、`≥D`、> 10°、> R，內點少於一半 → `hole`
- §7：傾角 > 5°、速度 > 0.3 m/s、`agl` > `drop_max_height`、< 0.3 m、合格幀 ≥ 8
- §8.8：距離 < 2 m、到期 ≥ 5 分鐘
- §5：過期是 > 500 ms；內插可以直接用最後一筆是 ≤ 100 ms，前後間距 > 100 ms 算內插不到；倒退是 ≥ 1 s

**原因的順序（B-5）**：

- `CheckReason` 的宣告順序就是 §7 的平手順序（`max_element` 取第一個最大值）
- `most_common` 照 §8.6 的順序，全部是 0 時回 `invalid_depth`
- §8.3 跳過的判斷順序是 0 個點 → `too_high` → `excluded` → `evaluate`

**座標系（B-8）**：

- 相機轉機身是 `(−y_c, x_c, z_c)`，水平座標系用 `Ry·Rx`
- 像素用 `Rᵀ` 投影回去、取 floor，用 RGB 內參
- `down_m = down + o.z + depth_m`，`Rz(yaw)`；yaw 走最短角度

**已經決定過、所以不報的**：

- 2D 前綴和不做（roadmap M1）
- 基準面在細格中心取值（issue 04）
- 倒退時兩個來源的上一筆一起重設（08）
- 重送的 `request_id` 交給 M2 處理（05、07、08）
- 推薦依收到的順序取幀（08 H9）

**測試品質**：

- 門檻兩側都有測（E-2）：tilted 6°／4°、moving 0.297／0.308、排除半徑剛好 2 m、到期差 1 ms、資料過期剛好 500 ms
- 測試只 include `decision_core.h`、`config.h`（E-3）
- 不 sleep、不連網（E-4）
