# The McapReplay regression tests: each replays the recorded inputs of a chain of the system (fixtures/isuzu_slice.mcap, a
# slice of all-sensors bag 4 of the Isuzu data) through the nodes of the ports and checks what they send.
find_package(hypha CONFIG REQUIRED)
find_package(GTest REQUIRED)

function(autoware_replay_test name source)
  add_executable(${name} ${source})
  target_link_libraries(${name} PRIVATE hypha::sdk hypha::testing_mcap GTest::gtest_main ${ARGN})
  target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(${name} PRIVATE
    AUTOWARE_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../fixtures/isuzu_slice.mcap"
    AUTOWARE_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../config")
  hypha_add_test(${name})
  set_tests_properties(${name} PROPERTIES LABELS autoware)   # scripts/build.sh runs the tests of a system by its label
endfunction()

autoware_replay_test(autoware_perception_replay_test test_perception_replay.cpp
  crop_box_filter_node ground_filter_node cluster_node shape_node remover_node tracker_node occupancy_grid_node)

autoware_replay_test(autoware_localization_replay_test test_localization_replay.cpp
  applanix_replay_node loader_node isuzu_initializer_core gyro_odometer_node gnss_poser_node ekf_node gnss_poser_geography_utils)
