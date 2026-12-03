# autoware_concatenate_and_time_sync: the concatenate and time sync of Autoware (concatenate_and_time_sync_node of
# autoware_pointcloud_preprocessor of autoware_universe) as one hypha triggered cycle, built against an installed Hypha SDK.
#
#   cmake -S ports/autoware_concatenate_and_time_sync -B build/autoware_concatenate_and_time_sync -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/autoware_concatenate_and_time_sync && ctest --test-dir build/autoware_concatenate_and_time_sync

cmake_minimum_required(VERSION 3.20)
project(autoware_concatenate_and_time_sync VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(Boost REQUIRED)            # PCL's point types use boost::mpl
find_package(PCL REQUIRED COMPONENTS common)
find_package(GTest REQUIRED)

# The messages of the output: the concatenation info, from autoware_msgs (the files as they are), in a directory that the
# ports share (ports/autoware_sensing_msgs/): one build may hold them all (systems/autoware).
hypha_generate_messages(
  PACKAGE autoware_sensing_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../autoware_sensing_msgs/msg"
  DEPENDS std_msgs geometry_msgs)

# The ROS 2 names of the upstream core (sensor_msgs::msg::PointCloud2, autoware_sensing_msgs::msg::ConcatenatedPointCloudInfo,
# builtin_interfaces::msg::Time, ...), generated as aliases of the SDK's and these types.
include("${CMAKE_CURRENT_SOURCE_DIR}/../ros2_names/ros2_names.cmake")
ros2_names(concatenate_ros2_headers PACKAGES
  std_msgs geometry_msgs sensor_msgs nav_msgs diagnostic_msgs autoware_sensing_msgs)

# The core: the matching of the clouds to a group, the concatenation of a group and its info, and the diagnostics decision.
add_library(concatenate_core STATIC
  src/concatenate_data/matching_policy.cpp
  src/concatenate_data/concatenation_diagnostics.cpp
  src/concatenate_data/combine_cloud_handler_base.cpp
  src/concatenate_data/combine_cloud_handler.cpp
  src/utility/memory.cpp)
target_include_directories(concatenate_core PUBLIC src inc ${CMAKE_CURRENT_SOURCE_DIR}/../rclcpp_stand_in/inc ${CMAKE_CURRENT_SOURCE_DIR}/../autoware_pcl_conversions/inc third_party/autoware_point_types third_party/point_cloud_msg_wrapper)
target_include_directories(concatenate_core SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})
target_compile_definitions(concatenate_core PUBLIC ${PCL_DEFINITIONS})
target_link_libraries(concatenate_core PUBLIC hypha_companions concatenate_ros2_headers hypha::sdk Eigen3::Eigen Boost::headers ${PCL_LIBRARIES})
target_compile_features(concatenate_core PUBLIC cxx_std_23)
target_compile_options(concatenate_core PRIVATE -Wall -Wextra -Wpedantic)

# The node: the cycle, and the process.
add_library(concatenate_node STATIC src/concatenate_and_time_sync_node.cpp)
target_link_libraries(concatenate_node PUBLIC concatenate_core hypha::sdk)
target_compile_features(concatenate_node PUBLIC cxx_std_23)
target_compile_options(concatenate_node PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(autoware_concatenate_and_time_sync src/autoware_concatenate_and_time_sync.cpp)
target_link_libraries(autoware_concatenate_and_time_sync PRIVATE concatenate_node)
target_compile_features(autoware_concatenate_and_time_sync PRIVATE cxx_std_23)
target_compile_options(autoware_concatenate_and_time_sync PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS autoware_concatenate_and_time_sync RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/autoware_concatenate_and_time_sync")

enable_testing()

# The upstream unit tests of the core: the matching policies, the concatenation info and its diagnostics, and the handler that
# concatenates a group.
foreach(test IN ITEMS test_matching_policy test_concatenation_info test_concatenation_diagnostics test_combine_cloud_handler)
  add_executable(${test} test/${test}.cpp)
  target_link_libraries(${test} PRIVATE concatenate_core GTest::gtest_main)
  target_compile_features(${test} PRIVATE cxx_std_23)
  hypha_add_test(${test})
endforeach()

# The step through StepHarness: the grouping, the timeout, the frames, the late clouds, the advanced matching and the motion.
add_executable(concatenate_step_test test/test_concatenate_step.cpp)
target_link_libraries(concatenate_step_test PRIVATE concatenate_node GTest::gtest_main)
target_compile_features(concatenate_step_test PRIVATE cxx_std_23)
target_compile_options(concatenate_step_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(concatenate_step_test PRIVATE
  CONCATENATE_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/concatenate_test.toml"
  CONCATENATE_MOTION_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/concatenate_motion_test.toml"
  CONCATENATE_ADVANCED_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/concatenate_advanced_test.toml")
hypha_add_test(concatenate_step_test)

# The started cycle on the bus: the clouds that wait for their group are views that a step keeps.
add_executable(concatenate_bus_test test/test_concatenate_bus.cpp)
target_link_libraries(concatenate_bus_test PRIVATE concatenate_node GTest::gtest_main)
target_compile_features(concatenate_bus_test PRIVATE cxx_std_23)
target_compile_options(concatenate_bus_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(concatenate_bus_test PRIVATE
  CONCATENATE_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/concatenate_test.toml")
hypha_add_test(concatenate_bus_test)
set_tests_properties(concatenate_bus_test PROPERTIES TIMEOUT 120)

# A configuration the node refuses: exit 78, never restarted; the usage line: exit 2; the shipped file runs.
set(CONCATENATE_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_concatenate_and_time_sync.toml")
foreach(case IN ITEMS missing badvalue queue bound text onecloud twisttype strategy unread malformed nofile)
  hypha_add_test(autoware_concatenate_and_time_sync_startup_${case} COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:autoware_concatenate_and_time_sync>
    -DCASE=${case}
    -DEXPECTED=78
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
    -DCONFIG=${CONCATENATE_CONFIG}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
endforeach()
hypha_add_test(autoware_concatenate_and_time_sync_startup_usage COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_concatenate_and_time_sync>
  -DCASE=usage
  -DEXPECTED=2
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${CONCATENATE_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
hypha_add_test(autoware_concatenate_and_time_sync_startup_runs COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_concatenate_and_time_sync>
  -DCASE=runs
  "-DEXPECTED=Process terminated due to timeout"
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${CONCATENATE_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
