# The McapReplay regression tests: each replays the recorded inputs of one node of the system (fixtures/mission.mcap,
# made by launch/record.sh) and compares what it sends with what the mission recorded.
find_package(hypha CONFIG REQUIRED)
find_package(GTest REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../../../ports/hypha_companions/hypha_companions.cmake")

function(nav2d_replay_test name source)
  add_executable(${name} ${source})
  target_link_libraries(${name} PRIVATE hypha_companions hypha::sdk hypha::testing_mcap GTest::gtest_main ${ARGN})
  target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(${name} PRIVATE
    NAV2D_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../fixtures/mission.mcap"
    NAV2D_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../config")
  hypha_add_test(${name})
  set_tests_properties(${name} PROPERTIES LABELS nav2d)   # scripts/build.sh runs the tests of a system by its label
endfunction()

nav2d_replay_test(nav2d_twist_mux_replay_test test_twist_mux_replay.cpp twist_mux_core)
nav2d_replay_test(nav2d_move_base_replay_test test_move_base_replay.cpp move_base_core)
nav2d_replay_test(nav2d_amcl_replay_test test_amcl_replay.cpp amcl_core)
nav2d_replay_test(nav2d_safety_watchdog_replay_test test_safety_watchdog_replay.cpp safety_watchdog_core)
nav2d_replay_test(nav2d_fixture_test test_fixture.cpp move_base_msgs)
nav2d_replay_test(nav2d_mission_test test_mission.cpp nav2d_mission_core)
