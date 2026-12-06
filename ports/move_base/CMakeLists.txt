# move_base: the ROS 1 navigation executive (ros-planning/navigation: move_base, costmap_2d, navfn,
# base_local_planner) as one hypha::CycleNode, built against an installed Hypha SDK.
#
#   cmake -S ports/move_base -B build/move_base -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/move_base && ctest --test-dir build/move_base

cmake_minimum_required(VERSION 3.20)
project(move_base VERSION 1.17.3 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")
find_package(GTest REQUIRED)

hypha_generate_messages(
  PACKAGE costmap_2d
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/msg_costmap"
  DEPENDS std_msgs geometry_msgs)

hypha_generate_messages(
  PACKAGE map_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/msg_map"
  DEPENDS std_msgs)

add_library(costmap_2d_core STATIC
  src/costmap_2d/costmap_2d.cpp
  src/costmap_2d/costmap_math.cpp
  src/costmap_2d/array_parser.cpp
  src/costmap_2d/footprint.cpp
  src/costmap_2d/layer.cpp
  src/costmap_2d/costmap_layer.cpp
  src/costmap_2d/costmap_2d_ros.cpp
  src/costmap_2d/costmap_2d_publisher.cpp
  src/costmap_2d/layered_costmap.cpp
  src/costmap_2d/observation_buffer.cpp
  src/costmap_2d/inflation_layer.cpp
  src/costmap_2d/obstacle_layer.cpp
  src/costmap_2d/voxel_layer.cpp
  src/voxel_grid/voxel_grid.cpp
  src/costmap_2d/static_layer.cpp)
# the target `costmap_2d` is the message package of the same name (VoxelGrid)
target_include_directories(costmap_2d_core PUBLIC inc)
target_link_libraries(costmap_2d_core PUBLIC hypha_companions costmap_2d map_msgs hypha::sdk)
target_compile_features(costmap_2d_core PUBLIC cxx_std_23)

add_library(navfn STATIC
  src/navfn/navfn.cpp
  src/navfn/navfn_ros.cpp)
target_link_libraries(navfn PUBLIC costmap_2d_core)

add_library(base_local_planner STATIC
  src/base_local_planner/trajectory_planner.cpp
  src/base_local_planner/map_grid.cpp
  src/base_local_planner/map_cell.cpp
  src/base_local_planner/trajectory.cpp
  src/base_local_planner/costmap_model.cpp
  src/base_local_planner/footprint_helper.cpp
  src/base_local_planner/goal_functions.cpp
  src/base_local_planner/map_grid_visualizer.cpp
  src/base_local_planner/trajectory_planner_ros.cpp)
target_link_libraries(base_local_planner PUBLIC costmap_2d_core)

hypha_generate_messages(
  PACKAGE move_base_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/msg"
  DEPENDS std_msgs geometry_msgs)

add_library(move_base_core STATIC
  src/move_base_node.cpp
  src/recovery_behaviors.cpp)
target_link_libraries(move_base_core PUBLIC navfn base_local_planner move_base_msgs hypha::sdk)
# the services as request and reply topics (the header the ports share)
target_include_directories(move_base_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../request_reply/inc)
target_compile_features(move_base_core PUBLIC cxx_std_23)
target_compile_options(move_base_core PRIVATE -Wall)  # -Wextra warns on upstream's headers

hypha_add_node(move_base src/move_base_main.cpp)
target_link_libraries(move_base PRIVATE move_base_core)
target_compile_options(move_base PRIVATE -Wall)

install(TARGETS move_base RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/move_base")

enable_testing()

function(move_base_test name source)
  add_executable(${name} ${source})
  target_link_libraries(${name} PRIVATE move_base_core GTest::gtest_main)
  target_include_directories(${name} PRIVATE test)
  target_compile_options(${name} PRIVATE -Wall)
  target_compile_definitions(${name} PRIVATE
    MOVE_BASE_SHIPPED_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/move_base.toml")
  hypha_add_test(${name})
endfunction()

# Upstream's own tests, from test/ of the packages (UPSTREAM.md says which are edited). Each has a main().
function(move_base_upstream_test name source)
  add_executable(${name} ${source})
  # ARGV2: a test without a main() of its own takes gtest's
  if(ARGV2)
    target_link_libraries(${name} PRIVATE move_base_core GTest::gtest_main)
  else()
    target_link_libraries(${name} PRIVATE move_base_core GTest::gtest)
  endif()
  target_include_directories(${name} PRIVATE test/upstream)
  target_compile_options(${name} PRIVATE -Wall)
  target_compile_definitions(${name} PRIVATE
    MOVE_BASE_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/test/upstream")
  hypha_add_test(${name})
endfunction()

move_base_upstream_test(upstream_array_parser_test test/upstream/array_parser_test.cpp)
move_base_upstream_test(upstream_coordinates_test test/upstream/coordinates_test.cpp)
move_base_upstream_test(upstream_line_iterator_test test/upstream/line_iterator_test.cpp)
move_base_upstream_test(upstream_map_grid_test test/upstream/map_grid_test.cpp gtest_main)
move_base_upstream_test(upstream_footprint_helper_test test/upstream/footprint_helper_test.cpp gtest_main)
move_base_upstream_test(upstream_voxel_grid_tests test/upstream/voxel_grid_tests.cpp)
move_base_upstream_test(upstream_path_calc_test test/upstream/path_calc_test.cpp)
target_sources(upstream_path_calc_test PRIVATE test/upstream/navfn/read_pgm_costmap.cpp)  # upstream's, from navfn/src
move_base_upstream_test(upstream_inflation_tests test/upstream/inflation_tests.cpp)
move_base_upstream_test(upstream_obstacle_tests test/upstream/obstacle_tests.cpp)

move_base_test(move_base_libs_test test/test_move_base_libs.cpp)
move_base_test(move_base_step_test test/test_move_base_step.cpp)
move_base_test(move_base_bus_test test/test_move_base_bus.cpp)
