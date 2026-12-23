# 開發板程式碼標準

> 起草日期：2026-12-01（M1 寫完之後）。大部分條文整理自 M1 已經在遵守的慣例，標 **〔新〕** 的是這次新加的，M1 的程式不一定符合。
>
> 2026-12-02 加上 G 節（程式碼壞味道）。
>
> 2026-12-07 開發板 ↔ server 確定不用 JSON（spec §9.1），B-5、D-1、G-3、G-5 的用詞改成 spec 的字串和線上代碼。
>
> 2026-12-07 A-1 加上 M2 的 `link`、回放程式、假 server。
>
> 2026-12-07 A-1 加上假 server → `core`：讀設定檔、印 spec 字串都用核心的函式（M2 02 review）。
>
> 2026-12-08 A-1 加上各支程式共用的 `program`（M2 02 review S3 的決定，M2 03 回放程式出現第三份時抽出），和回放程式 → `core`（讀設定檔）。
>
> 2026-12-08 A-1 的 `program` 加上 UDP socket（M2 04 review S3、R2-S1，M2 05 開發板綁 `command_port` 時抽出）和 `session_id`（M2 05 假 server 也要產生）。
>
> 2026-12-23 A-1 加上最小版橋接程式 `bridge`；深度的 TCP server 從回放程式抽到 `program`，兩支共用（M6 02）。
>
> 規則和參數以 [dev_board_spec.md](dev_board_spec.md)（`§`）為準；用詞以 [GLOSSARY.md](GLOSSARY.md) 為準。這份文件只管**程式怎麼寫**。
>
> 每條有編號，review 和報告引用時寫編號（例如「違反 B-3」）。不照做要在程式註解或 PR 說明寫理由。

## A. 架構

**A-1 分層和相依方向**
只允許下面的相依方向，不能反過來，也不能有循環：

```mermaid
graph LR
  dev_board[src/dev_board 主程式] --> link[src/link] & core[src/core] & program[src/program]
  replay[src/replay 回放程式] --> link & core & synthetic & program
  fake_server[src/fake_server 假 server] --> link & core & program
  bridge[src/bridge 橋接程式] --> link & core & downsample & program
  link --> core
  core --> downsample[src/downsample]
  synthetic[src/synthetic] --> downsample
  tests --> link & core & synthetic
```

- `downsample` 不依賴任何其他模組和第三方函式庫（橋接程式也要連結它）
- `synthetic` 只給測試和回放程式用，主程式不能連結
- `program` 是各支程式共用的小工具（停止訊號、UDP socket、深度的 TCP server、session_id），不依賴其他模組，函式庫和測試不用〔新，2026-12-08〕
- `link` 是通訊協定的純邏輯（TCP 幀表頭、server 訊息的編碼、ack／重送／去重／結果快取的狀態機），跟 `core` 一樣照 A-2：不開 socket、不讀時鐘，時間由呼叫端傳進來。socket 和 poll 迴圈放在各支程式（`dev_board`、`replay`、`fake_server`、`bridge`）〔新，2026-12-07〕
- 理由：橋接程式、開發板、測試共用同一份演算法，相依亂了就不能各自編譯

**A-2 核心不碰外界**
`src/core` 不開 socket、不開執行緒、不讀時鐘、不 sleep。讀檔只有 `config.cpp` 載入設定檔時可以。
時間（`Now`、sim time）一律由呼叫端傳進來。

- 理由：核心的所有行為都能在單元測試裡用指定的時間重現，H1V1 和 PC 結果一致

**A-3 公開介面和內部實作分開**
外面只能用 `decision_core.h` 和 `config.h`。`terrain`、`search` 這種內部用的模組，標頭檔開頭要寫「判斷核心內部用，不是公開介面」，放在自己的子 namespace（`dev_board::terrain`）。

**A-4 用事件驅動的介面**
核心的輸入是事件（`on_depth`、`on_attitude`、`on_tick`…），輸出是回傳的 `Results`。不用 callback、不用全域狀態。

- 理由：M2 的網路層只要把封包轉成事件，不用知道核心內部

**A-5 參數放設定檔，不寫死**

- §11 列的參數，和任何「之後可能要用實驗調」的數字，都放 `Config`，由 `config/dev_board.json` 讀
- spec 寫死的常數（例如 sim time 倒退的 1 秒）用具名的 `constexpr`（`kRollbackMs`），註解寫出處的 §
- 程式裡不能出現沒有名字的數字，0、1、2、0.5 這種意思一看就懂的除外

**A-6 設定檔在啟動時就檢查完**
`Config` 載入時檢查每個欄位的範圍，錯了丟 `ConfigError`，訊息包含欄位路徑。核心收到的 `Config` 一定是合法的，執行中不再檢查設定。

**A-7 檔案和函式的大小〔新〕**

- 函式超過 60 行、檔案超過 800 行，要拆或在註解寫為什麼不拆
- 一個函式只做 spec 裡的一件事（例如 §6.2 的一條規則）
- 理由：AI 容易產生很長、混好幾件事的函式，人很難逐行對照 spec

**A-8 不做沒要求的抽象〔新〕**
沒有第二個實作就不加介面、虛擬函式、template、工廠。roadmap 還沒到的階段（M2 之後）不先寫骨架。

## B. 業務核心

**B-1 每段規則都對得到 spec**
實作 spec 規則的函式或區塊，註解寫出 `§` 編號（例如 `// §8.4`）。spec 改了，用 `§` 搜得到要改的地方。

**B-2 不自己加規則**
spec 沒寫的行為不能自己決定。遇到 spec 沒寫清楚的情況：

1. 先問，決定寫進 issue（`.scratch/<feature>/issues/`）的 Comments 或 spec
2. 程式註解寫出依據（issue 編號或 §）

- 理由：AI 最常見的錯是「合理但沒人要求」的行為，例如自己挑門檻、自己補退回邏輯

**B-3 邊界情況要明確處理**
下面每一種都要有明確的處理和測試，不能靠「應該不會發生」：

- 深度像素是 0（無效）、NaN、inf、超出 `near_m`～`far_m`
- 量不到 `agl`（`std::optional` 是空的）
- sim time 倒退、資料過期、內插夾不住
- 請求重送、`request_id` 變小
- 空的格子、0 個點的區域、整幀無效

**B-4 「沒有值」用 `std::optional`**
可能沒有的值（`agl`、推薦點、原因）用 `std::optional`，不用 -1、0、NaN 這種特殊值代表「沒有」。

**B-5 原因代碼和順序照 spec**
`CheckReason`、`SuggestReason` 的成員和平手時的優先順序跟 spec（§7、§8.6、§9.2）一致，名稱跟 spec 裡的字串一樣。改順序要先改 spec。

**B-6 浮點數**

- 浮點數轉整數前，先用浮點數比範圍（很遠的點或 NaN 直接轉 int 是未定義行為）
- 比較門檻時寫清楚是 `<` 還是 `≤`，跟 spec 一致；用到容許誤差（epsilon）要具名並寫理由
- 編譯時保持 `-ffp-contract=off`，讓 PC 和 H1V1 在門檻附近結果一樣

**B-7 單位寫在名字上**
有單位的變數和欄位，名字以單位結尾：`_m`、`_ms`、`_mps`、`_deg`、`_cells`。角度內部用 rad 時不加後綴，但介面上的 `_deg` 一定要轉換。

**B-8 座標系寫清楚**
用到座標的地方註解寫是哪個座標系（NED、機身 FRD、相機、水平座標系），和正負方向。

## C. 錯誤處理

**C-1 呼叫端的錯丟例外，資料的問題回原因**

- 呼叫端用錯（例如深度幀尺寸跟設定不同）丟 `std::invalid_argument`，在標頭檔註解寫出來
- 資料本身不好（過期、無效像素太多）是正常情況，用 `reason` 回報，不丟例外

**C-2 不吞錯誤**
不能 `catch (...)` 之後什麼都不做。

## D. 命名和格式

**D-1 命名**

- 型別 `PascalCase`；函式、變數 `snake_case`；成員變數結尾加 `_`；常數 `kPascalCase`
- enum 成員用 spec 裡的小寫字串（`no_depth`）
- 領域概念用 `GLOSSARY.md` 的詞，不用它列在 _Avoid_ 的同義詞

**D-2 註解寫「為什麼」和「約定」**

- 標頭檔註解寫：做什麼、單位、空值的意思、什麼時候丟例外、呼叫端的責任
- 程式內的註解寫為什麼這樣做，不重述程式在做什麼
- 註解用繁體中文

**D-3 編譯不能有警告**
`-Wall -Wextra -Wpedantic -Wshadow` 下不能有警告。第三方函式庫用 `SYSTEM` include，不改它們的原始碼。

**D-4 C++17**
用 C++17，不用編譯器擴充。H1V1 的工具鏈是 GCC 10.4，不用它不支援的功能。

## E. 測試

**E-1 測試從 spec 推導〔新〕**
測試的期望值要從 spec 或手算得到，不能先跑程式再把輸出貼成期望值。測試名稱或註解寫出對應的 `§` 或 issue 的驗收條件。

- 理由：AI 同時寫實作和測試時，照實作寫的測試抓不到實作的錯

**E-2 每條規則都有會失敗的測試**
spec 的每條規則至少有一個「應該不合格」和一個「剛好合格」的案例，門檻兩邊各測一次。

**E-3 測試只用公開介面**
測試透過 `DecisionCore` 和 `Config` 測行為，不測內部函式的細節，這樣重構不會改到測試。`terrain`、`search` 有獨立測試價值時例外。

**E-4 不依賴真的時間和網路**
測試不 sleep、不連網，時間用 `Now{} + milliseconds(...)` 指定。

**E-5 兩個平台都要過**
合併前 `pc-debug`（ASan＋UBSan）和 `pc-release` 要過（CI 會跑）；改到核心時，本機還要跑 `h1v1`＋qemu。

## F. 流程

**F-1 一個 issue 一個 PR**
程式碼的修改從 issue 開始，一個 PR 對應一個 issue，PR 說明寫出驗收條件怎麼驗證。只改文件可以直接 commit 到 main。

**F-2 AI 寫的程式要有人審〔新〕**
AI 寫的程式合併前，人至少要：

1. 對照 spec 讀過業務規則那部分（B 類）
2. 看過測試的期望值是怎麼來的（E-1）
3. 確認 review 找到的問題都有結論（修掉、接受，或延後並記在 issue）

## G. 程式碼壞味道

**G-1 採用 Fowler 基準**
review 時照 Fowler《Refactoring》第 3 章的壞味道檢查（`supermatt:code-review` 的 Standards 方向內建）。壞味道是**提示**，不算違反：報出來的要判斷是修掉、接受，還是延後，結論記在 PR 或 issue。跟這份文件衝突時以這份文件為準（見 G-5）。

已經由其他條文涵蓋的：


| 壞味道                                       | 條文 |
| ---------------------------------------------- | ------ |
| Speculative Generality（為沒有的需求加抽象） | A-8  |
| Mysterious Name（名字看不出意思）            | D-1  |
| 空泛的測試、照抄原始碼的測試                 | E-1  |

**G-2 一個類別只為一件事改（Divergent Change）**
一個類別或檔案如果因為好幾個不相關的理由都要改，就要考慮拆開。`DecisionCore` 要特別注意：它同時管內插等待、投放前確認、推薦、排除清單、sim time 倒退。M2 要再加功能時，先看能不能放到獨立的模組，再由 `DecisionCore` 呼叫，不要再往裡面堆。

**G-3 enum 和字串的對應只有一份（Repeated Switches）**
`CheckReason`、`SuggestReason`、`DataState` 的對應各只能寫一次，不能每個地方各寫一個 switch：

- enum ↔ 字串（spec 裡的小寫字串）：log、測試都用它
- enum ↔ 線上代碼（server 組定的數字，spec §9.1）：編碼、解碼都用它

**G-4 常一起出現的資料包成型別（Data Clumps）**
核心內部同一組欄位或參數（例如 `north_m`、`east_m`）一直一起傳時，包成一個型別（例如已經有的 `WorldPoint`）。公開的 payload 結構不在此限（G-5）。

**G-5 刻意不照做的**
review 報出下面這些時不用修：

- **公開 payload 結構照 §9.2 的欄位平鋪**：`DropPoint`、`Position` 這類對應 §9.2 或 MAVLink 訊息的結構，欄位跟協定一對一，不為了 Data Clumps 包成小型別。理由：跟 spec 逐欄對照比較容易
- **enum 用 switch，不改成多型；switch 不寫 `default`**：每個 enum 成員都寫出來，漏寫時 `-Wall` 裡的 `-Wswitch` 會警告。理由：原因代碼是固定的清單，加成員時編譯器會指出每一處要改的地方
- **兩種時間用不同型別，不再包裝**：本機時間是 `Now`（`steady_clock`），sim time 是 `std::uint64_t` 毫秒。兩個型別不同不會混用，名字也加了 `_ms`（B-7），不算 Primitive Obsession
