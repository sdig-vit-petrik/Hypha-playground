# autoware_voxel_downsample: the voxel grid downsample filter of Autoware (autoware_downsample_filters)
# as one hypha triggered cycle, built against an installed Hypha SDK.
#
#   cmake -S ports/autoware_voxel_downsample -B build/autoware_voxel_downsample -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/autoware_voxel_downsample && ctest --test-dir build/autoware_voxel_downsample

cmake_minimum_required(VERSION 3.20)
project(autoware_voxel_downsample VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(GTest REQUIRED)

# The ROS 2 names of the upstream core (sensor_msgs::msg::PointCloud2, <sensor_msgs/msg/...hpp>),
# generated as aliases of the SDK's sensor_msgs types.
include("${CMAKE_CURRENT_SOURCE_DIR}/../ros2_names/ros2_names.cmake")
ros2_names(voxel_ros2_headers PACKAGES sensor_msgs std_msgs)

# The filter. The ROS 2 PointCloud2 iterator comes from ports/hypha_companions, through ros2_names (sensor_msgs/point_cloud2_iterator.hpp).
add_library(voxel_grid_downsample_filter STATIC
  src/voxel_grid_downsample_filter/faster_voxel_grid_downsample_filter.cpp
  src/voxel_grid_downsample_filter/voxel_grid_downsample_filter.cpp)
target_include_directories(voxel_grid_downsample_filter PUBLIC src)
target_link_libraries(voxel_grid_downsample_filter PUBLIC
  voxel_ros2_headers hypha::sdk Eigen3::Eigen)
target_compile_features(voxel_grid_downsample_filter PUBLIC cxx_std_23)
target_compile_options(voxel_grid_downsample_filter PRIVATE -Wall -Wextra -Wpedantic)

# The node: the cycle on the input clouds, and the process.
add_library(voxel_grid_downsample_node STATIC src/voxel_grid_downsample_node.cpp)
target_include_directories(voxel_grid_downsample_node PUBLIC inc)
target_link_libraries(voxel_grid_downsample_node PUBLIC voxel_grid_downsample_filter hypha::sdk)
target_compile_features(voxel_grid_downsample_node PUBLIC cxx_std_23)
target_compile_options(voxel_grid_downsample_node PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(autoware_voxel_downsample src/autoware_voxel_downsample.cpp)
target_link_libraries(autoware_voxel_downsample PRIVATE voxel_grid_downsample_node)
target_compile_features(autoware_voxel_downsample PRIVATE cxx_std_23)
target_compile_options(autoware_voxel_downsample PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS autoware_voxel_downsample RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/autoware_voxel_downsample")

enable_testing()

# The upstream unit test of the filter, unchanged.
add_executable(test_voxel_grid_downsample_filter test/test_voxel_grid_downsample_filter.cpp)
target_link_libraries(test_voxel_grid_downsample_filter PRIVATE voxel_grid_downsample_filter GTest::gtest_main)
target_compile_features(test_voxel_grid_downsample_filter PRIVATE cxx_std_23)
hypha_add_test(test_voxel_grid_downsample_filter)

set(VOXEL_DOWNSAMPLE_TEST_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/test/autoware_voxel_downsample_test.toml")

# The step through StepHarness, and the started cycle on the bus.
add_executable(voxel_downsample_step_test test/test_voxel_downsample_step.cpp)
add_executable(voxel_downsample_bus_test test/test_voxel_downsample_bus.cpp)
foreach(target voxel_downsample_step_test voxel_downsample_bus_test)
  target_link_libraries(${target} PRIVATE voxel_grid_downsample_node GTest::gtest_main)
  target_compile_features(${target} PRIVATE cxx_std_23)
  target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(${target} PRIVATE
    VOXEL_DOWNSAMPLE_TEST_CONFIG="${VOXEL_DOWNSAMPLE_TEST_CONFIG}")
  target_include_directories(${target} PRIVATE test)
  hypha_add_test(${target})
endforeach()
set_tests_properties(voxel_downsample_bus_test PROPERTIES TIMEOUT 120)

# The synthetic cloud source of the measurement (test/performance.sh); not a test.
add_executable(voxel_downsample_source test/voxel_source.cpp)
target_include_directories(voxel_downsample_source PRIVATE inc test)
target_link_libraries(voxel_downsample_source PRIVATE voxel_grid_downsample_filter hypha::sdk)
target_compile_features(voxel_downsample_source PRIVATE cxx_std_23)
target_compile_options(voxel_downsample_source PRIVATE -Wall -Wextra -Wpedantic)

# A configuration the node refuses: exit 78, never restarted; the usage line: exit 2.
set(VOXEL_DOWNSAMPLE_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_voxel_downsample.toml")
foreach(case IN ITEMS missing badvalue queue bound text unread malformed nofile)
  hypha_add_test(autoware_voxel_downsample_startup_${case} COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:autoware_voxel_downsample>
    -DCASE=${case}
    -DEXPECTED=78
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
    -DCONFIG=${VOXEL_DOWNSAMPLE_CONFIG}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
endforeach()
hypha_add_test(autoware_voxel_downsample_startup_usage COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_voxel_downsample>
  -DCASE=usage
  -DEXPECTED=2
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${VOXEL_DOWNSAMPLE_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
hypha_add_test(autoware_voxel_downsample_startup_runs COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_voxel_downsample>
  -DCASE=runs
  "-DEXPECTED=Process terminated due to timeout"
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${VOXEL_DOWNSAMPLE_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
