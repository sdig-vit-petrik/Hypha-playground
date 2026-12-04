# nav2d_sim: the plant of a 2D navigation stack as one hypha::CycleNode that drives /clock:
# a differential-drive robot in an occupancy grid, with its odometry, laser, IMU and wheels.
# Built against an installed Hypha SDK; there is no upstream.
#
#   cmake -S ports/nav2d_sim -B build/nav2d_sim -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/nav2d_sim && ctest --test-dir build/nav2d_sim

cmake_minimum_required(VERSION 3.20)
project(nav2d_sim VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
find_package(GTest REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")

add_library(nav2d_sim_core STATIC
  src/grid_map.cpp
  src/diff_drive.cpp
  src/nav2d_sim.cpp)
target_include_directories(nav2d_sim_core PUBLIC inc)
target_link_libraries(nav2d_sim_core PUBLIC hypha_companions hypha::sdk)
target_compile_features(nav2d_sim_core PUBLIC cxx_std_23)
target_compile_options(nav2d_sim_core PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(nav2d_sim src/nav2d_sim_node.cpp)
target_link_libraries(nav2d_sim PRIVATE nav2d_sim_core)
target_compile_options(nav2d_sim PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS nav2d_sim RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/nav2d_sim")

enable_testing()

function(nav2d_sim_test name source)
  add_executable(${name} ${source})
  target_link_libraries(${name} PRIVATE nav2d_sim_core GTest::gtest_main)
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(${name} PRIVATE
    NAV2D_SIM_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/nav2d_sim_test.toml"
    NAV2D_SIM_SHIPPED_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/nav2d_sim.toml")
  hypha_add_test(${name})
endfunction()

# The geometry and the kinematics, by hand.
nav2d_sim_test(grid_map_test test/test_grid_map.cpp)
nav2d_sim_test(diff_drive_test test/test_diff_drive.cpp)
# The step of the plant, through the step harness.
nav2d_sim_test(nav2d_sim_step_test test/test_nav2d_sim_step.cpp)
# The plant on the bus, with the clock it drives.
nav2d_sim_test(nav2d_sim_bus_test test/test_nav2d_sim_bus.cpp)
# The plant as its own process and a downstream cycle on simulated time, closing the loop.
add_executable(nav2d_sim_downstream_test test/test_nav2d_sim_downstream.cpp)
target_link_libraries(nav2d_sim_downstream_test PRIVATE nav2d_sim_core GTest::gtest_main)
target_compile_options(nav2d_sim_downstream_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(nav2d_sim_downstream_test PRIVATE
  NAV2D_SIM_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/nav2d_sim_test.toml"
  NAV2D_SIM_PROBE_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/nav2d_sim_probe.toml"
  NAV2D_SIM_BINARY="$<TARGET_FILE:nav2d_sim>")
add_dependencies(nav2d_sim_downstream_test nav2d_sim)
hypha_add_test(nav2d_sim_downstream_test)
