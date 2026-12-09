add_executable(dev_board_tests
  test_main.cpp
  test_config.cpp
  test_downsample.cpp
  test_link_describe.cpp
  test_drop_check.cpp
  test_exclusion.cpp
  test_height.cpp
  test_link_depth_tcp.cpp
  test_link_heartbeat.cpp
  test_link_mavlink_height.cpp
  test_link_recording.cpp
  test_link_reliability.cpp
  test_link_requests.cpp
  test_sim_time.cpp
  test_spec_strings.cpp
  test_stale_data.cpp
  test_suggest.cpp
  test_synthetic_depth.cpp
  test_synthetic_scenes.cpp
  test_third_party.cpp)
target_link_libraries(dev_board_tests PRIVATE
  dev_board_link dev_board_core depth_downsample synthetic_depth doctest mavlink nlohmann_json)

# 測試會讀 config/dev_board.json，從專案根目錄執行
add_test(NAME dev_board_tests COMMAND dev_board_tests WORKING_DIRECTORY ${PROJECT_SOURCE_DIR})
