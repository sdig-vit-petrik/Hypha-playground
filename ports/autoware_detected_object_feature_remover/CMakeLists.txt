# autoware_detected_object_feature_remover: the feature remover of Autoware (autoware_detected_object_feature_remover of
# autoware_universe) as one hypha triggered cycle, built against an installed Hypha SDK. PCL (the system's) is the cluster and OpenCV
# (the system's) the convex hull of its points.
#
#   cmake -S ports/autoware_detected_object_feature_remover -B build/autoware_detected_object_feature_remover -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/autoware_detected_object_feature_remover && ctest --test-dir build/autoware_detected_object_feature_remover

cmake_minimum_required(VERSION 3.20)
project(autoware_detected_object_feature_remover VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")
find_package(PCL REQUIRED COMPONENTS common)
find_package(OpenCV REQUIRED)  # 4.x of the builder image, or 5.x, which moved convexHull and minEnclosingCircle to its geometry module
find_package(GTest REQUIRED)

# The messages the objects are sent in, from directories that the ports share (one build may hold them all: systems/autoware).
hypha_generate_messages(
  PACKAGE unique_identifier_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../unique_identifier_msgs/msg")
hypha_generate_messages(
  PACKAGE autoware_perception_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../autoware_perception_msgs/msg"
  DEPENDS std_msgs geometry_msgs unique_identifier_msgs)
hypha_generate_messages(
  PACKAGE tier4_perception_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../tier4_perception_msgs/msg"
  DEPENDS std_msgs sensor_msgs autoware_perception_msgs)
include("${CMAKE_CURRENT_SOURCE_DIR}/../ros2_names/ros2_names.cmake")
ros2_names(remover_ros2_headers PACKAGES std_msgs geometry_msgs sensor_msgs autoware_perception_msgs tier4_perception_msgs)

# The core: the conversion of the objects with features into objects, and of a cluster into a convex hull.
add_library(remover_core STATIC lib/convert.cpp)
target_include_directories(remover_core PUBLIC include inc ${CMAKE_CURRENT_SOURCE_DIR}/../autoware_pcl_conversions/inc)
target_include_directories(remover_core SYSTEM PUBLIC ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(remover_core PUBLIC ${PCL_DEFINITIONS})
target_link_libraries(remover_core PUBLIC remover_ros2_headers hypha::sdk ${PCL_LIBRARIES} ${OpenCV_LIBS})
if(OpenCV_VERSION VERSION_GREATER_EQUAL 5)
  target_compile_options(remover_core PRIVATE -include opencv2/geometry.hpp)  # convexHull and minEnclosingCircle are there since 5.0
endif()
target_compile_features(remover_core PUBLIC cxx_std_23)
target_compile_options(remover_core PRIVATE -Wall -Wextra -Wpedantic)

# The node: the cycle, and the process.
add_library(remover_node STATIC src/feature_remover_node.cpp)
target_link_libraries(remover_node PUBLIC remover_core hypha_companions hypha::sdk)
target_compile_features(remover_node PUBLIC cxx_std_23)
target_compile_options(remover_node PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(autoware_detected_object_feature_remover src/autoware_detected_object_feature_remover.cpp)
target_link_libraries(autoware_detected_object_feature_remover PRIVATE remover_node)
target_compile_features(autoware_detected_object_feature_remover PRIVATE cxx_std_23)
target_compile_options(autoware_detected_object_feature_remover PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS autoware_detected_object_feature_remover RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/autoware_detected_object_feature_remover")

enable_testing()

# The upstream unit test of the core, as it is.
add_executable(test_convert test/test_convert.cpp)
target_link_libraries(test_convert PRIVATE remover_core GTest::gtest_main)
target_compile_features(test_convert PRIVATE cxx_std_23)
hypha_add_test(test_convert)

# The step through StepHarness, with the shipped parameter file.
add_executable(feature_remover_step_test test/test_feature_remover_step.cpp)
target_link_libraries(feature_remover_step_test PRIVATE remover_node GTest::gtest_main)
target_compile_features(feature_remover_step_test PRIVATE cxx_std_23)
target_compile_options(feature_remover_step_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(feature_remover_step_test PRIVATE
  FEATURE_REMOVER_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_detected_object_feature_remover.toml")
hypha_add_test(feature_remover_step_test)

# A configuration the node refuses: exit 78, never restarted; the usage line: exit 2; the shipped file: it starts and keeps running.
set(REMOVER_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_detected_object_feature_remover.toml")
foreach(case IN ITEMS missing badvalue queue text unread malformed nofile)
  hypha_add_test(autoware_detected_object_feature_remover_startup_${case} COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:autoware_detected_object_feature_remover>
    -DCASE=${case}
    -DEXPECTED=78
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
    -DCONFIG=${REMOVER_CONFIG}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
endforeach()
hypha_add_test(autoware_detected_object_feature_remover_startup_usage COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_detected_object_feature_remover>
  -DCASE=usage
  -DEXPECTED=2
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${REMOVER_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
hypha_add_test(autoware_detected_object_feature_remover_startup_runs COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_detected_object_feature_remover>
  -DCASE=runs
  "-DEXPECTED=Process terminated due to timeout"
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${REMOVER_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
