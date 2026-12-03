# autoware_multi_object_tracker: the multi object tracker of Autoware (autoware_multi_object_tracker of autoware_universe) as one hypha
# cycle, built against an installed Hypha SDK.
#
#   cmake -S ports/autoware_multi_object_tracker -B build/autoware_multi_object_tracker -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/autoware_multi_object_tracker && ctest --test-dir build/autoware_multi_object_tracker

cmake_minimum_required(VERSION 3.20)
project(autoware_multi_object_tracker VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(Boost REQUIRED)
find_package(GTest REQUIRED)

# The messages of the detections and the tracks, from directories that the ports share (one build may hold them all: systems/autoware).
hypha_generate_messages(
  PACKAGE unique_identifier_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../unique_identifier_msgs/msg")
hypha_generate_messages(
  PACKAGE autoware_perception_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../autoware_perception_msgs/msg"
  DEPENDS std_msgs geometry_msgs unique_identifier_msgs)
include("${CMAKE_CURRENT_SOURCE_DIR}/../ros2_names/ros2_names.cmake")
ros2_names(tracker_ros2_headers PACKAGES
  std_msgs geometry_msgs nav_msgs diagnostic_msgs unique_identifier_msgs autoware_perception_msgs)

# muSSP, the solver of the assignment, as it is.
add_library(tracker_mussp STATIC
  third_party/mussp/Graph.cpp third_party/mussp/Node.cpp third_party/mussp/Sink.cpp third_party/mussp/mussp.cpp)
target_include_directories(tracker_mussp PUBLIC third_party)
target_compile_features(tracker_mussp PUBLIC cxx_std_23)

# The core: the trackers, the motion models, the association, the merger, the input manager and the processor.
file(GLOB_RECURSE TRACKER_LIB_SOURCES CONFIGURE_DEPENDS lib/*.cpp)
add_library(tracker_core STATIC
  ${TRACKER_LIB_SOURCES}
  third_party/autoware_utils_geometry/boost_polygon_utils.cpp
  src/processor/processor.cpp
  src/processor/input_manager.cpp
  src/debugger/debugger.cpp
  src/multi_object_tracker_core.cpp)
target_include_directories(tracker_core PUBLIC include src inc ${CMAKE_CURRENT_SOURCE_DIR}/../rclcpp_stand_in/inc third_party third_party/autoware_utils_geometry third_party/autoware_utils_math)
target_link_libraries(tracker_core PUBLIC hypha_companions tracker_mussp tracker_ros2_headers hypha::sdk Eigen3::Eigen Boost::headers)
target_compile_features(tracker_core PUBLIC cxx_std_23)

# The node: the cycle, and the process.
add_library(tracker_node STATIC src/multi_object_tracker_node.cpp)
target_include_directories(tracker_node PUBLIC inc)
target_link_libraries(tracker_node PUBLIC tracker_core hypha::sdk)
target_compile_features(tracker_node PUBLIC cxx_std_23)
target_compile_options(tracker_node PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(autoware_multi_object_tracker src/autoware_multi_object_tracker.cpp)
target_link_libraries(autoware_multi_object_tracker PRIVATE tracker_node)
target_compile_features(autoware_multi_object_tracker PRIVATE cxx_std_23)
target_compile_options(autoware_multi_object_tracker PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS autoware_multi_object_tracker RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/autoware_multi_object_tracker")

enable_testing()

# The upstream unit tests of the trackers, the uuid generator and the overlap manager, with the scenario generator they use
# (the tests of the node, upstream's test_multi_object_tracker.cpp, need rclcpp and rosbag2: the node here is tested through StepHarness).
add_executable(test_tracker_core
  test/test_bench.cpp
  test/test_utils.cpp
  test/test_vehicle_tracker.cpp
  test/test_uuid_generator.cpp
  test/test_tracker_overlap_manager.cpp)
target_include_directories(test_tracker_core PRIVATE test)
target_link_libraries(test_tracker_core PRIVATE tracker_core GTest::gtest_main)
target_compile_features(test_tracker_core PRIVATE cxx_std_23)
hypha_add_test(test_tracker_core)

# A configuration the node refuses: exit 78, never restarted; the usage line: exit 2; the shipped file: it starts and keeps running.
set(TRACKER_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_multi_object_tracker.toml")
foreach(case IN ITEMS missing badvalue tracker profile nochannel odometry merged text unread malformed nofile)
  hypha_add_test(autoware_multi_object_tracker_startup_${case} COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:autoware_multi_object_tracker>
    -DCASE=${case}
    -DEXPECTED=78
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
    -DCONFIG=${TRACKER_CONFIG}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
endforeach()
hypha_add_test(autoware_multi_object_tracker_startup_usage COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_multi_object_tracker>
  -DCASE=usage
  -DEXPECTED=2
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${TRACKER_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
hypha_add_test(autoware_multi_object_tracker_startup_runs COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_multi_object_tracker>
  -DCASE=runs
  "-DEXPECTED=Process terminated due to timeout"
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${TRACKER_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)

# The step through StepHarness, with the shipped parameter file.
add_executable(multi_object_tracker_step_test test/test_multi_object_tracker_step.cpp)
target_link_libraries(multi_object_tracker_step_test PRIVATE tracker_node GTest::gtest_main)
target_compile_features(multi_object_tracker_step_test PRIVATE cxx_std_23)
target_compile_options(multi_object_tracker_step_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(multi_object_tracker_step_test PRIVATE
  TRACKER_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_multi_object_tracker.toml"
  TRACKER_TEST_DIR="${CMAKE_CURRENT_BINARY_DIR}")
hypha_add_test(multi_object_tracker_step_test)
