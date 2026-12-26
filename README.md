# XR 救災無人機：開發板

規格 [dev_board_spec.md](dev_board_spec.md)、進度 [roadmap.md](roadmap.md)、跨組問題 [discussion.md](discussion.md)、手動測試 [docs/manual-tests.md](docs/manual-tests.md)。

## 編譯與測試（PC）

需要 CMake ≥ 3.21、Ninja、支援 C++17 的 GCC 或 Clang。不用連網。

```bash
cmake --preset pc-debug
```

```bash
cmake --build --preset pc-debug
```

```bash
ctest --preset pc-debug
```

開發板程式、回放程式和假 server（各開一個終端機，從專案根目錄執行，Ctrl-C 結束；步驟見 [docs/manual-tests.md](docs/manual-tests.md) 的 M2 一節）：

```bash
build/pc-debug/fake_server config/dev_board.json fake_server.log
```

```bash
build/pc-debug/replay config/dev_board.json
```

回放程式的選項：`--scene <名字>` 選場景（預設 `flat-3m`，名字寫錯會印清單）、`--fps <N>`、`--mavlink-offset-ms <毫秒>`；執行中按 `d` 停掉／恢復深度、`m` 停掉／恢復 MAVLink：

```bash
build/pc-debug/replay config/dev_board.json --scene flat-7.5m --fps 5 --mavlink-offset-ms 2000
```

```bash
build/pc-debug/dev_board config/dev_board.json
```

錄檔和離線回放（PC 上；H1V1 的 rootfs 是 ramdisk，不要在板子上加 `--record`；`--record` 不會蓋掉已經存在的檔案）：

```bash
build/pc-debug/dev_board config/dev_board.json --record rec.bin
```

```bash
build/pc-debug/dev_board config/dev_board.json --replay-offline rec.bin
```

```bash
build/pc-debug/replay config/dev_board.json --play rec.bin
```

`pc-debug` 開 ASan＋UBSan；量時間用 `pc-release`。

開 PR 和推到 main 時，GitHub Actions 會跑 `pc-debug` 和 `pc-release`（[ci.yml](.github/workflows/ci.yml)）。`h1v1` 的工具鏈不能公開，要在本機跑。

## 橋接程式（接 Gazebo，PC）

最小版：訂閱 Gazebo 的 `/depth_camera`，降採樣後用 TCP 送給開發板程式，代替回放程式的深度。只送深度，姿態和位置要由 PX4 用 MAVLink 送到 `network.mavlink_port`（spec §4），沒有的話會回 `no_px4`。

需要 Gazebo Jetty 的 gz-transport，所以平常的 preset 不編。沒裝 Gazebo 時用 Docker（先照 [docs/demo/gazebo](docs/demo/gazebo/README.md) 建 `rescue-gz`）：

```bash
docker build -t rescue-gz-bridge src/bridge
```

```bash
docker run --rm --user "$(id -u):$(id -g)" -v "$PWD:$PWD" -w "$PWD" rescue-gz-bridge bash -c 'cmake --preset bridge && cmake --build --preset bridge'
```

在跑 Gazebo 的那台（同一個容器或系統）執行。第二個參數可以換 topic；每 5 秒印一次收到幾幀：

```bash
build/bridge/bridge config/dev_board.json
```

## PX4 SITL＋Gazebo（PC）

在 Docker 裡跑官方 PX4＋Gazebo Jetty＋Gazebo 組的模型和場景，接上橋接程式。先照上一節建好 `rescue-gz`、編好橋接程式，再建 image（第一次要下載和編譯 PX4，image 約 10 GB）：

```bash
docker build -t rescue-px4 sim
```

開 PX4、Gazebo、橋接程式，並讓 PX4 多送一份 MAVLink 到 `network.mavlink_port`。第一個參數是場景，預設九宮格 `rescue_lesson3`；第二個是開發板的 IP，預設 `127.0.0.1`。Ctrl-C 全部結束：

```bash
sim/start.sh
```

印出 `Ready for takeoff!` 後，另開終端機讓無人機飛到定點懸停（north、east、相機離地，公尺；第四個參數是巡航高度）：

```bash
sim/fly.sh 0 0 4
```

開發板程式和假 server 照平常在主機上跑。[sim/measure.py](sim/measure.py) 量 Gazebo 的真值，[sim/recording_stats.py](sim/recording_stats.py) 從錄檔算實際頻率。

## 交叉編譯（H1V1）

2026-11-24 用課程的工具鏈（GCC 10.4、glibc 2.35）編譯、在 qemu 跑過測試，還沒在板子上驗證。

從課程的 Docker image 把工具鏈複製到本機（約 813 MB，只要做一次；不要放進 repo）：

```bash
mkdir -p ~/toolchains && docker run --rm --network none --user "$(id -u):$(id -g)" -v ~/toolchains:/out --entrypoint cp nt98690-course:d6d4ddb0c -a /opt/arm/aarch64-ca73-linux-gnueabihf-10.4.0 /out/
```

編譯（`H1V1_TOOLCHAIN_PREFIX` 會存進 cache，之後不用再設；sysroot 工具鏈內建，見 [cmake/h1v1.cmake](cmake/h1v1.cmake)）：

```bash
H1V1_TOOLCHAIN_PREFIX=~/toolchains/aarch64-ca73-linux-gnueabihf-10.4.0/bin/aarch64-ca73-linux-gnu- cmake --preset h1v1
```

```bash
cmake --build --preset h1v1
```

在 PC 上用 qemu 跑測試（要裝 `qemu-user-static`）：

```bash
qemu-aarch64-static -L ~/toolchains/aarch64-ca73-linux-gnueabihf-10.4.0/aarch64-ca73-linux-gnu/sysroot build/h1v1/tests/dev_board_tests
```

## 目錄

| 路徑 | 內容 |
| ---- | ---- |
| `config/dev_board.json` | §11 參數、連線、相機內參 |
| `src/core/` | 判斷核心：不碰網路的函式庫 |
| `src/link/` | 通訊的純邏輯：開發板和 server 兩端、暫定編碼（`wire.cpp`）、錄檔和離線回放，不開 socket、不讀時鐘 |
| `src/downsample/` | 深度降採樣，橋接程式和合成深度共用，不依賴其他程式 |
| `src/synthetic/` | 合成深度：不用 Gazebo 產生深度幀，測試和回放程式用 |
| `src/dev_board/` | 開發板主程式：socket 和 poll 迴圈 |
| `src/replay/` | 回放程式：PC 上代替橋接程式，當 TCP server 送合成深度 |
| `src/bridge/` | 橋接程式：PC 上把 Gazebo 的深度降採樣後用 TCP 送給開發板 |
| `sim/` | PX4 SITL＋Gazebo 的 Docker image、啟動和飛行腳本，只在 PC 上測試用 |
| `src/fake_server/` | 假 server：PC 上收開發板的訊息，印出並寫檔 |
| `src/program/` | 各支程式共用的小工具（停止訊號、UDP socket、深度的 TCP server、session_id） |
| `tests/` | 單元測試 |
| `third_party/` | 第三方函式庫原始碼 |
