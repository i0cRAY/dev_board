# 推薦點搜尋過程動畫 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在 `docs/demo/` 加一支 2-pit 場景的推薦搜尋動畫（MP4＋GIF），給投影片自動播放。

**Architecture:** `docs/demo/tool/overlay.cpp` 的判斷地圖改成可以只畫一部分搜尋位置、把一些位置變淡、選擇性畫框和推薦點；用它產生不重複的影格（PPM）和 ffmpeg concat 清單（每張圖停多久）、字幕清單。`compose.sh` 加字幕，`make.sh` 用 ffmpeg 接成 MP4 和 GIF。

**Tech Stack:** C++17（g++，同 `make.sh` 的旗標）、ImageMagick、ffmpeg 7。

**Spec:** `docs/superpowers/specs/2026-12-15-search-animation-design.md`

## Global Constraints

- 每格顏色和推薦點一律用 `DecisionCore` 的輸出（`DropSuggestion.places`、`point`），工具只照 §8.4 重算 margin 來演出選點，不自己判斷地形
- 畫面跟現有判斷地圖一樣：960×720、同樣的綠／紅／斜線／格線／黃框／黃點
- 長度 15～20 秒；文字繁體中文，白字黑邊（同 `compose.sh` 的 `label`）
- 編譯不能有警告：`-Wall -Wextra -Wpedantic -Wshadow`（D-3）
- 工具不在 CMake 和 CI 裡（README 已寫），驗證用重新產生＋比對＋看影格
- 只改文件和展示工具：直接 commit 到 main（使用者的習慣）

## Review Focus

- 重構後現有的 `map/*.png`、`combined/*.png` 要跟重構前一模一樣：`git status docs/demo/map docs/demo/combined` 沒有變更（Task 1 Step 3）
- 工具重算的選點跟核心不同（例如平手的順序）：執行時比對，不同就 `return 1` 並印出兩者（Task 2 Step 2）
- 推薦失敗的場景（5-slope 沒有 `point`）不能拿來做動畫：動畫只做 2-pit，找不到 `point` 時印錯誤並 `return 1`（Task 2 Step 2）
- 影格數爆量：搜尋位置約 1,500 個，不能每個位置一張圖；影格總數 ≤ 250（Task 2 Step 4 檢查）
- GIF 檔案太大放不進投影片：GIF ≤ 15 MB，否則降成 12 fps 或縮成 720 寬（Task 3 Step 3 檢查）

---

### Task 1: 判斷地圖可以部分繪製（不改現有輸出）

**Files:**
- Modify: `docs/demo/tool/overlay.cpp`

**Interfaces:**
- Produces:
  ```cpp
  // 判斷地圖要畫哪些東西。預設值 = 現有的完整地圖
  struct MapView {
      std::size_t shown = SIZE_MAX;   // places[0, shown) 塗色，其他照「沒有判斷」畫灰
      std::vector<char> dimmed;       // 依 places 的索引；非 0 的格子變淡（mix 白色 0.6）。空的 = 都不淡
      std::optional<std::size_t> box; // 在 places[*box] 畫黃色內外框（zone_boxes）
      bool show_point = true;         // 推薦點的黃點和它的內外框
  };
  Image render_map(const Config& config, const Run& r, const MapView& view = {});
  DropPoint center_of(const PlaceCheck& p, double cell_m);  // forward_m/right_m = 格數·s，其他欄位 0
  ```

- [ ] **Step 1: 記下重構前的輸出**

Run: `bash docs/demo/tool/make.sh && git status --short docs/demo`
Expected: 沒有任何變更（工作目錄乾淨，產生結果跟 commit 的一樣）

- [ ] **Step 2: 實作 `MapView` 和新的 `render_map`**

`place_lookup` 只收 `places[0, shown)`；`dimmed` 的格子在塗色後 `mix(c, kWhite, 0.6)`（格線照畫）。框用現有的 `zone_boxes`，中心用 `center_of`。

- [ ] **Step 3: 確認現有輸出不變**

Run: `bash docs/demo/tool/make.sh && git status --short docs/demo`
Expected: 沒有警告，沒有任何變更

- [ ] **Step 4: Commit**

```bash
git add docs/demo/tool/overlay.cpp
git commit -m "docs(demo): 判斷地圖可以只畫一部分搜尋位置（給動畫用）"
```

### Task 2: 動畫的影格和時間表

**Files:**
- Modify: `docs/demo/tool/overlay.cpp`

**Interfaces:**
- Consumes: Task 1 的 `MapView`、`render_map`、`center_of`
- Produces（給 Task 3 的檔案格式，都在 `<out_dir>/anim/`）：
  - `f0000.ppm`…：不重複的影格
  - `list.txt`：ffmpeg concat 格式，每張 `file 'fNNNN.png'` ＋ `duration <秒>`，最後一張重複一次（concat 的規定）。檔名寫 `.png`：Task 3 會把 PPM 加字之後轉成 PNG
  - `captions.txt`：每行 `fNNNN<TAB>字幕`，沒有字幕的影格不列

- [ ] **Step 1: 實作 `std::vector<int> margins(const DropSuggestion& s, int rings)`**

照核心 `search::choose` 的定義（`src/core/search.cpp`）：合格位置的 margin = 周圍 `(2·rings+1)²` 格（含自己）合格的數量；不合格的位置是 0。依 `places` 的索引回傳。`rings` 用 `config.suggest.neighbor_rings`。

- [ ] **Step 2: 實作選點順序並跟核心比對**

`std::vector<std::size_t> ranking(const DropSuggestion& s, const std::vector<int>& margin)`：合格位置的索引，依 margin 由大到小、格數平方距離由小到大、`places` 索引由小到大（核心用 `<`，先出現的贏）。`main` 裡 2-pit 的 `ranking[0]` 的格數 ×s 不等於 `point->forward_m`、`right_m` 時印出兩者並 `return 1`；沒有 `point` 時印錯誤並 `return 1`。

- [ ] **Step 3: 實作 `void save_animation(const Config& config, const Run& r, const std::string& dir)`**

分鏡照 spec。時間表（秒）由實作決定，條件：

- 滑框：前 10 個位置每個一張、各 0.4 秒；之後每張推進的位置數逐漸加倍，滑框總長約 8 秒。每張都 `box = 最新判完的位置`
- 暫停說明：挑「離坑最近的紅格」（`reason == terrain` 且離 (0,0) 最近）和推薦點旁邊的一個綠格，各一張 2 秒，字幕分別是 `框碰到坑 → 不合格`、`框裡都正常 → 合格`
- 選點：一張把 margin 不滿分（< `(2·rings+1)²`）的合格位置變淡，字幕 `周圍也要合格`，2 秒；一張只留 `ranking` 前 1 名不淡、`box` 在它上面，字幕 `選離正下方最近的`，1.5 秒；最後一張 `show_point = true`、字幕 `推薦點`，2.5 秒
- 其他影格 `show_point = false`

`main` 在現有輸出之後對 2-pit 呼叫它（`out + "/anim"`）。`make.sh` 的 `mkdir -p` 加上 `"$work/anim"`。

- [ ] **Step 4: 檢查影格**

Run: `DEMO_KEEP=<scratchpad>/work bash docs/demo/tool/make.sh`（make.sh 在這個 Task 加上：`DEMO_KEEP` 有值時，結束前把 `$work` 複製過去，方便看中間檔）
Expected: 沒有警告；`ls anim/*.ppm | wc -l` ≤ 250；`list.txt` 的 duration 加總 15～20；打開第 1 張、暫停的 2 張、最後 1 張看：框在正確的格子、最後一張的黃點跟 `map/2-pit.png` 同一格

- [ ] **Step 5: Commit**

```bash
git add docs/demo/tool/overlay.cpp docs/demo/tool/make.sh
git commit -m "docs(demo): 產生推薦搜尋動畫的影格和時間表"
```

### Task 3: 字幕、接成影片、README

**Files:**
- Modify: `docs/demo/tool/compose.sh`、`docs/demo/tool/make.sh`、`docs/demo/README.md`
- Create: `docs/demo/animation/2-pit.mp4`、`docs/demo/animation/2-pit.gif`（產生的）

- [ ] **Step 1: `compose.sh` 處理 `anim/`**

每張 `anim/fNNNN.ppm`：左上加「機頭」（同地圖），下方接一條 960×80 白底，置中放 `captions.txt` 裡的字幕（沒有就空白），字型同合併版的場景說明（`$bold`、30pt、`#222`）。輸出 `anim/fNNNN.png`。

- [ ] **Step 2: `make.sh` 接成影片**

```bash
ffmpeg -y -loglevel error -f concat -safe 0 -i "$work/anim/list.txt" -vf fps=25,format=yuv420p -c:v libx264 -crf 20 "$work/anim/2-pit.mp4"
ffmpeg -y -loglevel error -f concat -safe 0 -i "$work/anim/list.txt" -vf "fps=15,split[a][b];[a]palettegen[p];[b][p]paletteuse" "$work/anim/2-pit.gif"
```

複製到 `docs/demo/animation/`。

- [ ] **Step 3: 檢查影片**

Run: `bash docs/demo/tool/make.sh && ffprobe -v error -show_entries format=duration -of csv=p=0 docs/demo/animation/2-pit.mp4 && ls -l docs/demo/animation/`
Expected: 長度 15～20 秒；GIF ≤ 15 MB；用 `ffmpeg -ss <秒> -frames:v 1` 抽 3 張（滑框中、暫停、結尾）看字幕和畫面

- [ ] **Step 4: README 補一段**

在 `combined/` 那段後面加：`animation/2-pit.mp4`（另有 GIF）是 2-pit 的搜尋過程，三段（滑框、說明紅綠、選點），給投影片自動播放；顏色和推薦點都是核心的輸出，選點的演出照 §8.4 重算 margin，跟核心比對過。

- [ ] **Step 5: 確認現有圖沒變，Commit**

Run: `git status --short docs/demo`
Expected: 只有 `animation/`、`README.md`、`tool/` 有變更

```bash
git add docs/demo
git commit -m "docs(demo): 推薦搜尋過程動畫（2-pit）"
git push
```
