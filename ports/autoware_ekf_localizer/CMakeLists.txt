# autoware_ekf_localizer: the EKF localizer of Autoware (autoware_ekf_localizer of autoware_core) as one hypha cycle, built
# against an installed Hypha SDK.
#
#   cmake -S ports/autoware_ekf_localizer -B build/autoware_ekf_localizer -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/autoware_ekf_localizer && ctest --test-dir build/autoware_ekf_localizer

cmake_minimum_required(VERSION 3.20)
project(autoware_ekf_localizer VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(GTest REQUIRED)

# The message of the stack that the node sends, from autoware_internal_msgs (the file as it is, but for its time).
# The package is shared by several ports (ports/autoware_internal_debug_msgs/): one build may hold them all (systems/autoware).
hypha_generate_messages(
  PACKAGE autoware_internal_debug_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../autoware_internal_debug_msgs/msg")

# The ROS 2 names of the upstream core (nav_msgs::msg::Odometry, geometry_msgs::msg::PoseWithCovarianceStamped,
# diagnostic_msgs::msg::DiagnosticStatus, ...), generated as aliases of the SDK's types.
include("${CMAKE_CURRENT_SOURCE_DIR}/../ros2_names/ros2_names.cmake")
ros2_names(ekf_ros2_headers PACKAGES
  std_msgs geometry_msgs nav_msgs diagnostic_msgs std_srvs autoware_internal_debug_msgs)

# autoware_kalman_filter of autoware_core, as it is (Eigen only).
add_library(ekf_kalman_filter STATIC
  third_party/autoware_kalman_filter/src/kalman_filter.cpp
  third_party/autoware_kalman_filter/src/time_delay_kalman_filter.cpp)
target_include_directories(ekf_kalman_filter PUBLIC third_party/autoware_kalman_filter/include)
target_link_libraries(ekf_kalman_filter PUBLIC Eigen3::Eigen)
target_compile_features(ekf_kalman_filter PUBLIC cxx_std_23)
target_compile_options(ekf_kalman_filter PRIVATE -Wall -Wextra -Wpedantic)

# The core: the filter and its utilities. inc/ has the stand-ins of what upstream takes from rclcpp, tf2 and fmt; third_party/
# the headers of autoware_utils and tf2 that are used as they are.
add_library(ekf_core STATIC
  src/ekf_localizer.cpp
  third_party/autoware_localization_util/src/covariance_ellipse.cpp
  src/utils/covariance.cpp
  src/utils/diagnostics.cpp
  src/utils/mahalanobis.cpp
  src/utils/measurement.cpp
  src/utils/state_transition.cpp
  src/utils/warning_message.cpp)
# `src/` and the port itself: the core includes "utils/..." and its tests "src/ekf_localizer.hpp", as upstream's do.
target_include_directories(ekf_core PUBLIC src . inc ${CMAKE_CURRENT_SOURCE_DIR}/../rclcpp_stand_in/inc ${CMAKE_CURRENT_SOURCE_DIR}/../request_reply/inc third_party third_party/autoware_utils_geometry third_party/autoware_utils_system third_party/autoware_localization_util/include)
target_link_libraries(ekf_core PUBLIC hypha_companions ekf_kalman_filter ekf_ros2_headers hypha::sdk Eigen3::Eigen)
target_compile_features(ekf_core PUBLIC cxx_std_23)
target_compile_options(ekf_core PRIVATE -Wall -Wextra -Wpedantic)

enable_testing()

# The upstream unit tests of autoware_kalman_filter and of the core, as they are.
add_executable(test_kalman_filter
  third_party/autoware_kalman_filter/test/test_kalman_filter.cpp
  third_party/autoware_kalman_filter/test/test_time_delay_kalman_filter.cpp)
target_link_libraries(test_kalman_filter PRIVATE ekf_kalman_filter GTest::gtest_main)
target_compile_features(test_kalman_filter PRIVATE cxx_std_23)
hypha_add_test(test_kalman_filter)

add_executable(test_ekf_core
  test/test_ekf_localizer.cpp
  test/utils/test_aged_object_queue.cpp
  test/utils/test_covariance.cpp
  test/utils/test_mahalanobis.cpp
  test/utils/test_measurement.cpp
  test/utils/test_numeric.cpp
  test/utils/test_state_transition.cpp
  test/utils/test_string.cpp
  test/utils/test_warning_message.cpp)
target_link_libraries(test_ekf_core PRIVATE ekf_core GTest::gtest_main)
target_compile_features(test_ekf_core PRIVATE cxx_std_23)
hypha_add_test(test_ekf_core)

# The node: the cycle, and the process.
add_library(ekf_node STATIC src/ekf_localizer_node.cpp)
target_include_directories(ekf_node PUBLIC inc)
target_link_libraries(ekf_node PUBLIC ekf_core hypha::sdk)
target_compile_features(ekf_node PUBLIC cxx_std_23)
target_compile_options(ekf_node PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(autoware_ekf_localizer src/autoware_ekf_localizer.cpp)
target_link_libraries(autoware_ekf_localizer PRIVATE ekf_node)
target_compile_features(autoware_ekf_localizer PRIVATE cxx_std_23)
target_compile_options(autoware_ekf_localizer PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS autoware_ekf_localizer RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/autoware_ekf_localizer")

# The step through StepHarness, with the shipped parameter file.
add_executable(ekf_localizer_step_test test/test_ekf_localizer_step.cpp)
target_link_libraries(ekf_localizer_step_test PRIVATE ekf_node GTest::gtest_main)
target_compile_features(ekf_localizer_step_test PRIVATE cxx_std_23)
target_compile_options(ekf_localizer_step_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(ekf_localizer_step_test PRIVATE
  EKF_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_ekf_localizer.toml"
  EKF_TEST_DIR="${CMAKE_CURRENT_BINARY_DIR}")
hypha_add_test(ekf_localizer_step_test)

# A configuration the node refuses: exit 78, never restarted; the usage line: exit 2.
set(EKF_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_ekf_localizer.toml")
foreach(case IN ITEMS missing badvalue text unread malformed nofile)
  hypha_add_test(autoware_ekf_localizer_startup_${case} COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:autoware_ekf_localizer>
    -DCASE=${case}
    -DEXPECTED=78
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
    -DCONFIG=${EKF_CONFIG}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
endforeach()
hypha_add_test(autoware_ekf_localizer_startup_usage COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_ekf_localizer>
  -DCASE=usage
  -DEXPECTED=2
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${EKF_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
hypha_add_test(autoware_ekf_localizer_startup_runs COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_ekf_localizer>
  -DCASE=runs
  "-DEXPECTED=Process terminated due to timeout"
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${EKF_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
