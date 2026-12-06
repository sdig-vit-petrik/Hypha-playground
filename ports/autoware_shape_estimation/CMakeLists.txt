# autoware_shape_estimation: the shape estimation of Autoware (autoware_shape_estimation of autoware_universe: the rule-based
# estimation, no TensorRT model) as one hypha triggered cycle, built against an installed Hypha SDK. PCL (the system's) is the
# cluster and OpenCV (the system's) the minimum area rectangle of the models.
#
#   cmake -S ports/autoware_shape_estimation -B build/autoware_shape_estimation -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/autoware_shape_estimation && ctest --test-dir build/autoware_shape_estimation

cmake_minimum_required(VERSION 3.20)
project(autoware_shape_estimation VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(Boost REQUIRED)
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
hypha_generate_messages(
  PACKAGE autoware_internal_debug_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../autoware_internal_debug_msgs/msg")
include("${CMAKE_CURRENT_SOURCE_DIR}/../ros2_names/ros2_names.cmake")
ros2_names(shape_ros2_headers PACKAGES
  std_msgs geometry_msgs sensor_msgs autoware_perception_msgs tier4_perception_msgs autoware_internal_debug_msgs)

# The core: the models, the correctors and the filters, and the estimator that chooses them by the label.
file(GLOB_RECURSE SHAPE_SOURCES CONFIGURE_DEPENDS lib/*.cpp)
add_library(shape_core STATIC ${SHAPE_SOURCES})
target_include_directories(shape_core PUBLIC include inc ${CMAKE_CURRENT_SOURCE_DIR}/../autoware_pcl_conversions/inc third_party third_party/autoware_utils_system)
target_include_directories(shape_core SYSTEM PUBLIC ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(shape_core PUBLIC ${PCL_DEFINITIONS})
target_link_libraries(shape_core PUBLIC hypha_companions shape_ros2_headers hypha::sdk Eigen3::Eigen Boost::headers ${PCL_LIBRARIES} ${OpenCV_LIBS})
if(OpenCV_VERSION VERSION_GREATER_EQUAL 5)
  target_compile_options(shape_core PRIVATE -include opencv2/geometry.hpp)  # convexHull and minEnclosingCircle are there since 5.0
endif()
target_compile_features(shape_core PUBLIC cxx_std_23)
target_compile_options(shape_core PRIVATE -Wall -Wextra -Wpedantic)

# The node: the cycle, and the process.
add_library(shape_node STATIC src/shape_estimation_node.cpp)
target_link_libraries(shape_node PUBLIC shape_core hypha::sdk)
target_compile_features(shape_node PUBLIC cxx_std_23)
target_compile_options(shape_node PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(autoware_shape_estimation src/autoware_shape_estimation.cpp)
target_link_libraries(autoware_shape_estimation PRIVATE shape_node)
target_compile_features(autoware_shape_estimation PRIVATE cxx_std_23)
target_compile_options(autoware_shape_estimation PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS autoware_shape_estimation RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/autoware_shape_estimation")

enable_testing()

# The upstream unit tests of the core, as they are.
foreach(test IN ITEMS test_corrector_utils shape_estimation/test_shape_estimator)
  get_filename_component(name ${test} NAME)
  add_executable(${name} test/${test}.cpp)
  target_link_libraries(${name} PRIVATE shape_core GTest::gtest_main)
  target_compile_features(${name} PRIVATE cxx_std_23)
  hypha_add_test(${name})
endforeach()

# The step through StepHarness, with the shipped parameter file.
add_executable(shape_estimation_step_test test/test_shape_estimation_step.cpp)
target_link_libraries(shape_estimation_step_test PRIVATE shape_node GTest::gtest_main)
target_compile_features(shape_estimation_step_test PRIVATE cxx_std_23)
target_compile_options(shape_estimation_step_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(shape_estimation_step_test PRIVATE
  SHAPE_ESTIMATION_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_shape_estimation.toml")
hypha_add_test(shape_estimation_step_test)

# A configuration the node refuses: exit 78, never restarted; the usage line: exit 2; the shipped file: it starts and keeps running.
set(SHAPE_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_shape_estimation.toml")
foreach(case IN ITEMS missing badvalue queue text unread malformed nofile)
  hypha_add_test(autoware_shape_estimation_startup_${case} COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:autoware_shape_estimation>
    -DCASE=${case}
    -DEXPECTED=78
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
    -DCONFIG=${SHAPE_CONFIG}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
endforeach()
hypha_add_test(autoware_shape_estimation_startup_usage COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_shape_estimation>
  -DCASE=usage
  -DEXPECTED=2
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${SHAPE_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
hypha_add_test(autoware_shape_estimation_startup_runs COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_shape_estimation>
  -DCASE=runs
  "-DEXPECTED=Process terminated due to timeout"
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${SHAPE_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
