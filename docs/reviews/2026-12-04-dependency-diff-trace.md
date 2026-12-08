# 相依方向追查：從 git 紀錄找 Clean Architecture 的違反

> 追查日期：2026-12-04　對象：`main` @ `53d7fb4`
>
> 依據：[CODING_STANDARDS.md](../../CODING_STANDARDS.md) 的 A-1、A-2；[M1 code review](2026-12-02-m1-code-review.md) 的架構檢查表

## 1. 起點

把模組畫成 Clean Architecture 的同心圓時，對照實際的 `#include` 和 CMake，發現程式裡有三條跨模組的相依。A-1 規定的方向是：

```mermaid
graph LR
  dev_board[src/dev_board 主程式] --> core[src/core]
  core --> downsample[src/downsample]
  synthetic[src/synthetic] --> downsample
  tests --> core & synthetic
```

用 `git log -S` 找出每條相依是哪個 commit 加的：

```bash
git log --format='%h %ad %s' --date=short -S'#include "core/config.h"' -- src/synthetic
git log --format='%h %ad %s' --date=short -S'#include "downsample/downsample.h"' -- src/core
git log --format='%h %ad %s' --date=short -S'nlohmann_json' -- CMakeLists.txt
```

## 2. 結果總覽

| 日期 | commit | 加了什麼 | 違反條文？ | 12-02 review 有抓到？ |
| ---- | ------ | -------- | ---------- | --------------------- |
| 11-24 | `68b1938` 建立專案骨架 | core 連結 `nlohmann_json` | 否，A-2 允許 `config.cpp` 讀檔 | 沒提 |
| 11-25 | `203f6f1` PR #2 | `synthetic` include `core/config.h` | **是**，A-1 只允許 `synthetic → downsample` | **沒抓到** |
| 11-25 | `7e86f90` 優化 02 內容 | core include `downsample.h` | 否，A-1 允許 `core → downsample` | 有，判定符合 |
| 12-02 | `a24c5ad` | 寫出 CODING_STANDARDS（A-1 首次出現） | — | — |

三條相依都在標準寫出來**之前**就存在。12-02 的 review 回頭檢查時，A-1 打了 ✅：

> | A-1 分層和相依方向 | ✅ 符合 | core 對 downsample 只用到 `kMaxFarM`；`dev_board` 不連結 `synthetic`；沒有循環 |

## 3. 程式碼的變化

### 3.1 漏掉的違反：`203f6f1`（PR #2）`synthetic → core`

```bash
git show 203f6f1 -- src/synthetic/synthetic_depth.h
```

```diff
+++ b/src/synthetic/synthetic_depth.h
@@ -0,0 +1,69 @@
+#pragma once
+
+#include <cstdint>
+#include <vector>
+
+#include "core/config.h"
+
+// 不用 Gazebo 就能產生深度幀：測試和回放程式用，開發板主程式不連結。
+namespace dev_board::synthetic {
 ...
+std::vector<std::uint16_t> synthesize_depth(const Scene& scene, const Config::Camera& camera,
```

- 合成深度要用相機參數，所以直接拿 core 的 `Config::Camera`
- CMake 裡 `synthetic_depth` 只連結 `depth_downsample`，沒連 core。只用到標頭裡的 struct，**編譯照樣會過**，沒有任何工具報錯

```cmake
add_library(synthetic_depth STATIC src/synthetic/synthetic_depth.cpp)
target_include_directories(synthetic_depth PUBLIC src)
target_link_libraries(synthetic_depth PRIVATE depth_downsample)
```

### 3.2 有抓到、合規：`7e86f90` `core → downsample`

```bash
git show 7e86f90 -- src/core/config.cpp src/downsample/downsample.h
```

```diff
--- a/src/core/config.cpp
+++ b/src/core/config.cpp
@@ -8,6 +8,8 @@
 #include <sstream>
 #include <utility>
 
+#include "downsample/downsample.h"
+
 namespace dev_board {
 namespace {
 
@@ -155,7 +157,7 @@ Config::Camera read_camera(Section s) {
     c.depth = read_intrinsics(s.section("depth"));
     c.rgb = read_intrinsics(s.section("rgb"));
     c.near_m = s.positive("near_m", kMaxLengthM);
-    c.far_m = s.positive("far_m", 65.535);  // uint16 公釐的上限
+    c.far_m = s.positive("far_m", kMaxFarM);
     c.t_cam = s.vector3("t_cam");

--- a/src/downsample/downsample.h
+++ b/src/downsample/downsample.h
@@ -5,6 +5,8 @@
 
 namespace dev_board {
 
+constexpr double kMaxFarM = 65.535;  // uint16 公釐的上限
+
 // 一張深度影像的大小（像素）
 struct ImageSize {
```

- 目的是讓 `65.535` 只寫一次（之後的 A-5：沒有名字的數字），方向合規
- core 只用這一個常數，降採樣本身是 PC 橋接程式在做
- 這個 commit 直接進 main、沒開 PR。照現在的 F-1 算違反，但當時還沒有 F-1

### 3.3 刻意的例外：`68b1938` core 連結 JSON 函式庫

```bash
git show 68b1938 -- CMakeLists.txt
```

```diff
+add_library(nlohmann_json INTERFACE)
+target_include_directories(nlohmann_json SYSTEM INTERFACE third_party)
 ...
+add_library(dev_board_core STATIC src/core/config.cpp)
+target_include_directories(dev_board_core PUBLIC src)
+target_link_libraries(dev_board_core PRIVATE nlohmann_json)
```

- 照 Clean Architecture，讀 JSON 設定檔屬於最外圈，不該在核心
- A-2 明文允許 `config.cpp` 載入設定檔，算**有理由、有記錄的取捨**

## 4. 為什麼會漏

1. **規則是事後整理的。** A-1 是 12-02 照 M1 的程式寫出來的，整理時就漏了 `synthetic → core` 這條邊，所以文件從第一天就跟程式不符
2. **review 抽查，沒有逐一核對。** review 檢查了 core 的 include，沒有看每個模組的 include
3. **編譯器不會抓。** `#include` 不受 `target_link_libraries` 限制，只用到標頭裡的 struct 時，連結階段也不會失敗

## 5. 結論和處理

- 規則寫了、review 也做了，一條**沒有工具檢查**的規則還是會漏
- 建議處理方式：**改文件**。`synthetic` 要照設定檔的相機參數產生深度，依賴 `Config` 合理，所以在 A-1 補上 `synthetic → core`，並在 M1 review 報告註記這次漏檢
- 另一種做法是讓 `synthetic` 自己定義相機參數型別，但同一個結構會寫兩份，不建議
- 防止再發生：在 CI 加一個檢查，用 `grep` 比對每個模組的 `#include` 是否符合 A-1 的方向
