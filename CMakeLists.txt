cmake_minimum_required(VERSION 3.21)
project(dev_board LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(DEV_BOARD_SANITIZE "Enable ASan and UBSan" OFF)
add_compile_options(-Wall -Wextra -Wpedantic -Wshadow)
# aarch64 的 GCC 預設會把乘加合併成一個指令，門檻附近的結果會跟 PC 不同
add_compile_options(-ffp-contract=off)
if(DEV_BOARD_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()

# 第三方函式庫都只有標頭檔（third_party/README.md）
add_library(nlohmann_json INTERFACE)
target_include_directories(nlohmann_json SYSTEM INTERFACE third_party)
add_library(doctest INTERFACE)
target_include_directories(doctest SYSTEM INTERFACE third_party)
add_library(mavlink INTERFACE)
target_include_directories(mavlink SYSTEM INTERFACE third_party)

add_library(dev_board_core STATIC src/core/config.cpp src/core/decision_core.cpp src/core/search.cpp src/core/spec_strings.cpp
  src/core/terrain.cpp)
target_include_directories(dev_board_core PUBLIC src)
target_link_libraries(dev_board_core PRIVATE nlohmann_json)

# 橋接程式也會連結，所以不能依賴其他函式庫
add_library(depth_downsample STATIC src/downsample/downsample.cpp)
target_include_directories(depth_downsample PUBLIC src)

# 測試和回放程式用，開發板主程式不連結
add_library(synthetic_depth STATIC src/synthetic/synthetic_depth.cpp src/synthetic/scenes.cpp)
target_include_directories(synthetic_depth PUBLIC src)
target_link_libraries(synthetic_depth PRIVATE depth_downsample)

# 每幀 30 萬條射線，不最佳化的話場景測試會慢 5～10 倍；ASan、UBSan 照樣有開
target_compile_options(depth_downsample PRIVATE $<$<CONFIG:Debug>:-O2>)
target_compile_options(synthetic_depth PRIVATE $<$<CONFIG:Debug>:-O2>)

# 通訊的純邏輯（A-1）：不開 socket、不讀時鐘，socket 和 poll 迴圈在各支程式
add_library(dev_board_link STATIC src/link/board_link.cpp src/link/depth_reader.cpp src/link/describe.cpp src/link/depth_tcp.cpp
  src/link/messages.cpp src/link/offline_replay.cpp src/link/px4_mavlink.cpp src/link/recording.cpp src/link/server_link.cpp src/link/wire.cpp)
target_include_directories(dev_board_link PUBLIC src)
target_link_libraries(dev_board_link PUBLIC dev_board_core PRIVATE mavlink)

add_executable(dev_board src/dev_board/main.cpp src/dev_board/depth_connection.cpp)
target_link_libraries(dev_board PRIVATE dev_board_link dev_board_core)

# 回放程式：代替橋接程式送合成深度、代替 PX4 送 MAVLink（PC 上用）
add_executable(replay src/replay/main.cpp)
target_link_libraries(replay PRIVATE dev_board_link dev_board_core synthetic_depth mavlink)

# 假 server：收開發板的訊息，印出並寫檔（PC 上用）
add_executable(fake_server src/fake_server/main.cpp)
target_link_libraries(fake_server PRIVATE dev_board_link dev_board_core)

# 橋接程式：Gazebo 的深度 topic → 降採樣 → TCP（§4）。要有 Gazebo Jetty 的 gz-transport，所以預設不編
option(DEV_BOARD_BRIDGE "Build the Gazebo depth bridge (needs gz-transport and gz-msgs from Gazebo Jetty)" OFF)
if(DEV_BOARD_BRIDGE)
  find_package(gz-transport REQUIRED)
  find_package(gz-msgs REQUIRED)
  add_executable(bridge src/bridge/main.cpp)
  target_link_libraries(bridge PRIVATE dev_board_link dev_board_core depth_downsample
    gz-transport::gz-transport gz-msgs::gz-msgs)
endif()

enable_testing()
add_subdirectory(tests)
