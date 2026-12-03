# autoware_probabilistic_occupancy_grid_map: the pointcloud based occupancy grid map of Autoware (autoware_probabilistic_occupancy_grid_map
# of autoware_universe) as one hypha triggered cycle, built against an installed Hypha SDK. Upstream's node runs on a GPU (CUDA kernels):
# the kernels are functions of the host here (UPSTREAM.md).
#
#   cmake -S ports/autoware_probabilistic_occupancy_grid_map -B build/autoware_probabilistic_occupancy_grid_map -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/autoware_probabilistic_occupancy_grid_map && ctest --test-dir build/autoware_probabilistic_occupancy_grid_map

cmake_minimum_required(VERSION 3.20)
project(autoware_probabilistic_occupancy_grid_map VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(GTest REQUIRED)

# The ROS 2 names of the upstream core (sensor_msgs::msg::PointCloud2, nav_msgs::msg::OccupancyGrid, geometry_msgs::msg::Pose), generated
# as aliases of the SDK's types. The debug message package is shared by several ports (ports/autoware_internal_debug_msgs/): one build may
# hold them all (systems/autoware).
hypha_generate_messages(
  PACKAGE autoware_internal_debug_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../autoware_internal_debug_msgs/msg")
include("${CMAKE_CURRENT_SOURCE_DIR}/../ros2_names/ros2_names.cmake")
ros2_names(occupancy_grid_ros2_headers PACKAGES
  std_msgs geometry_msgs sensor_msgs nav_msgs autoware_internal_debug_msgs)

# The core: the grid map of a frame (fixed blind spot), the filter that merges the frames, and the ray tracing and the kernels they run on.
add_library(occupancy_grid_core STATIC
  src/occupancy_grid_map_base.cpp
  src/occupancy_grid_map_fixed.cpp
  src/occupancy_grid_map_fixed_kernel.cpp
  src/binary_bayes_filter_updater.cpp
  src/utils.cpp
  src/utils_kernel.cpp)
target_include_directories(occupancy_grid_core PUBLIC src inc ${CMAKE_CURRENT_SOURCE_DIR}/../rclcpp_stand_in/inc third_party/autoware_utils_math)
target_link_libraries(occupancy_grid_core PUBLIC hypha_companions occupancy_grid_ros2_headers hypha::sdk Eigen3::Eigen)
target_compile_features(occupancy_grid_core PUBLIC cxx_std_23)

# The node: the cycle on the clouds, and the process.
add_library(occupancy_grid_node STATIC src/pointcloud_based_occupancy_grid_map_node.cpp)
target_link_libraries(occupancy_grid_node PUBLIC occupancy_grid_core hypha::sdk)
target_compile_features(occupancy_grid_node PUBLIC cxx_std_23)
target_compile_options(occupancy_grid_node PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(autoware_probabilistic_occupancy_grid_map src/autoware_probabilistic_occupancy_grid_map.cpp)
target_link_libraries(autoware_probabilistic_occupancy_grid_map PRIVATE occupancy_grid_node)
target_compile_features(autoware_probabilistic_occupancy_grid_map PRIVATE cxx_std_23)
target_compile_options(autoware_probabilistic_occupancy_grid_map PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS autoware_probabilistic_occupancy_grid_map RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/autoware_probabilistic_occupancy_grid_map")

enable_testing()

# The upstream unit test of the cost translation tables, as it is.
add_executable(test_cost_value test/test_cost_value.cpp)
target_link_libraries(test_cost_value PRIVATE occupancy_grid_core GTest::gtest_main)
target_compile_features(test_cost_value PRIVATE cxx_std_23)
hypha_add_test(test_cost_value)

# The grid map of a frame and the filter, on grids worked out by hand.
add_executable(test_occupancy_grid_map test/test_occupancy_grid_map.cpp)
target_link_libraries(test_occupancy_grid_map PRIVATE occupancy_grid_core GTest::gtest_main)
target_compile_features(test_occupancy_grid_map PRIVATE cxx_std_23)
target_compile_options(test_occupancy_grid_map PRIVATE -Wall -Wextra -Wpedantic)
hypha_add_test(test_occupancy_grid_map)

# The step through StepHarness, with the shipped parameter file and the same with the single frame mode.
add_executable(occupancy_grid_step_test test/test_occupancy_grid_step.cpp)
target_link_libraries(occupancy_grid_step_test PRIVATE occupancy_grid_node GTest::gtest_main)
target_compile_features(occupancy_grid_step_test PRIVATE cxx_std_23)
target_compile_options(occupancy_grid_step_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(occupancy_grid_step_test PRIVATE
  OCCUPANCY_GRID_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_probabilistic_occupancy_grid_map.toml"
  OCCUPANCY_GRID_SINGLE_FRAME_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/single_frame_test.toml")
hypha_add_test(occupancy_grid_step_test)

# A configuration a node refuses: exit 78, never restarted; the usage line: exit 2.
set(config "${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_probabilistic_occupancy_grid_map.toml")
foreach(case IN ITEMS missing badvalue queue text projective toolarge unread malformed nofile)
  hypha_add_test(autoware_probabilistic_occupancy_grid_map_startup_${case} COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:autoware_probabilistic_occupancy_grid_map>
    -DCASE=${case}
    -DEXPECTED=78
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
    -DCONFIG=${config}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
endforeach()
hypha_add_test(autoware_probabilistic_occupancy_grid_map_startup_usage COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_probabilistic_occupancy_grid_map>
  -DCASE=usage
  -DEXPECTED=2
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${config}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
hypha_add_test(autoware_probabilistic_occupancy_grid_map_startup_runs COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_probabilistic_occupancy_grid_map>
  -DCASE=runs
  "-DEXPECTED=Process terminated due to timeout"
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${config}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
