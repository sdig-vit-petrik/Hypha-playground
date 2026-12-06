# autoware_crop_box_filter: the crop box filter of Autoware (autoware_crop_box_filter of autoware_core) as one hypha
# triggered cycle, built against an installed Hypha SDK.
#
#   cmake -S ports/autoware_crop_box_filter -B build/autoware_crop_box_filter -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/autoware_crop_box_filter && ctest --test-dir build/autoware_crop_box_filter

cmake_minimum_required(VERSION 3.20)
project(autoware_crop_box_filter VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(GTest REQUIRED)

# The ROS 2 names of the upstream core (sensor_msgs::msg::PointCloud2, geometry_msgs::msg::TransformStamped,
# builtin_interfaces::msg::Time), generated as aliases of the SDK's types.
include("${CMAKE_CURRENT_SOURCE_DIR}/../ros2_names/ros2_names.cmake")
ros2_names(crop_box_ros2_headers PACKAGES sensor_msgs std_msgs geometry_msgs)

# The filter. The ROS 2 PointCloud2 iterator comes from ports/hypha_companions, through ros2_names (sensor_msgs/point_cloud2_iterator.hpp).
add_library(crop_box_filter_core STATIC src/crop_box_filter.cpp)
target_include_directories(crop_box_filter_core PUBLIC src)
target_link_libraries(crop_box_filter_core PUBLIC hypha_companions crop_box_ros2_headers hypha::sdk Eigen3::Eigen)
target_compile_features(crop_box_filter_core PUBLIC cxx_std_23)
target_compile_options(crop_box_filter_core PRIVATE -Wall -Wextra -Wpedantic)

# The node: the cycle on the input clouds, and the process.
add_library(crop_box_filter_node STATIC src/crop_box_filter_node.cpp)
target_include_directories(crop_box_filter_node PUBLIC inc)
target_link_libraries(crop_box_filter_node PUBLIC crop_box_filter_core hypha::sdk)
target_compile_features(crop_box_filter_node PUBLIC cxx_std_23)
target_compile_options(crop_box_filter_node PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(autoware_crop_box_filter src/autoware_crop_box_filter.cpp)
target_link_libraries(autoware_crop_box_filter PRIVATE crop_box_filter_node)
target_compile_features(autoware_crop_box_filter PRIVATE cxx_std_23)
target_compile_options(autoware_crop_box_filter PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS autoware_crop_box_filter RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/autoware_crop_box_filter")

enable_testing()

# The upstream unit test of the filter, unchanged.
add_executable(test_crop_box_filter test/test_crop_box_filter.cpp)
target_link_libraries(test_crop_box_filter PRIVATE crop_box_filter_core GTest::gtest_main)
target_compile_features(test_crop_box_filter PRIVATE cxx_std_23)
hypha_add_test(test_crop_box_filter)

# The step through StepHarness.
add_executable(crop_box_step_test test/test_crop_box_step.cpp)
target_link_libraries(crop_box_step_test PRIVATE crop_box_filter_node GTest::gtest_main)
target_compile_features(crop_box_step_test PRIVATE cxx_std_23)
target_compile_options(crop_box_step_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(crop_box_step_test PRIVATE
  CROP_BOX_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/crop_box_test.toml"
  CROP_BOX_NEGATIVE_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/crop_box_negative_test.toml"
  CROP_BOX_FRAMES_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/crop_box_frames_test.toml")
hypha_add_test(crop_box_step_test)

# A configuration the node refuses: exit 78, never restarted; the usage line: exit 2.
set(CROP_BOX_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_crop_box_filter.toml")
foreach(case IN ITEMS missing badvalue queue bound text unread malformed nofile)
  hypha_add_test(autoware_crop_box_filter_startup_${case} COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:autoware_crop_box_filter>
    -DCASE=${case}
    -DEXPECTED=78
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
    -DCONFIG=${CROP_BOX_CONFIG}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
endforeach()
hypha_add_test(autoware_crop_box_filter_startup_usage COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_crop_box_filter>
  -DCASE=usage
  -DEXPECTED=2
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${CROP_BOX_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
hypha_add_test(autoware_crop_box_filter_startup_runs COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_crop_box_filter>
  -DCASE=runs
  "-DEXPECTED=Process terminated due to timeout"
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${CROP_BOX_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
