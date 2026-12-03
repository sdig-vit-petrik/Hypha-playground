# autoware_gyro_odometer: the gyro odometer of Autoware (autoware_gyro_odometer of autoware_core) as one hypha cycle,
# built against an installed Hypha SDK.
#
#   cmake -S ports/autoware_gyro_odometer -B build/autoware_gyro_odometer -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/autoware_gyro_odometer && ctest --test-dir build/autoware_gyro_odometer

cmake_minimum_required(VERSION 3.20)
project(autoware_gyro_odometer VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(GTest REQUIRED)

# The ROS 2 names of the upstream core (sensor_msgs::msg::Imu, geometry_msgs::msg::TwistStamped,
# builtin_interfaces::msg::Time, diagnostic_msgs::msg::DiagnosticStatus), generated as aliases of the SDK's types.
include("${CMAKE_CURRENT_SOURCE_DIR}/../ros2_names/ros2_names.cmake")
ros2_names(gyro_odometer_ros2_headers PACKAGES sensor_msgs std_msgs geometry_msgs diagnostic_msgs)

# The core: the queues and the fusion, and the diagnostics decision. rclcpp/time.hpp of inc/ is the stand-in for the one
# type of rclcpp that the core uses.
add_library(gyro_odometer_core STATIC src/gyro_odometer.cpp src/gyro_odometer_diagnostics.cpp)
target_include_directories(gyro_odometer_core PUBLIC src inc ${CMAKE_CURRENT_SOURCE_DIR}/../rclcpp_stand_in/inc third_party/autoware_utils_geometry)
target_link_libraries(gyro_odometer_core PUBLIC hypha_companions gyro_odometer_ros2_headers hypha::sdk)
target_compile_features(gyro_odometer_core PUBLIC cxx_std_23)
target_compile_options(gyro_odometer_core PRIVATE -Wall -Wextra -Wpedantic)

# The node: the cycle, and the process.
add_library(gyro_odometer_node STATIC src/gyro_odometer_node.cpp)
target_link_libraries(gyro_odometer_node PUBLIC gyro_odometer_core hypha::sdk Eigen3::Eigen)
target_compile_features(gyro_odometer_node PUBLIC cxx_std_23)
target_compile_options(gyro_odometer_node PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(autoware_gyro_odometer src/autoware_gyro_odometer.cpp)
target_link_libraries(autoware_gyro_odometer PRIVATE gyro_odometer_node)
target_compile_features(autoware_gyro_odometer PRIVATE cxx_std_23)
target_compile_options(autoware_gyro_odometer PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS autoware_gyro_odometer RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/autoware_gyro_odometer")

enable_testing()

# The upstream unit tests of the core.
foreach(test IN ITEMS test_gyro_odometer test_gyro_odometer_diagnostics)
  add_executable(${test} test/${test}.cpp)
  target_link_libraries(${test} PRIVATE gyro_odometer_core GTest::gtest_main)
  target_compile_features(${test} PRIVATE cxx_std_23)
  hypha_add_test(${test})
endforeach()

# The step through StepHarness, with the shipped parameter file.
add_executable(gyro_odometer_step_test test/test_gyro_odometer_step.cpp)
target_link_libraries(gyro_odometer_step_test PRIVATE gyro_odometer_node GTest::gtest_main)
target_compile_features(gyro_odometer_step_test PRIVATE cxx_std_23)
target_compile_options(gyro_odometer_step_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(gyro_odometer_step_test PRIVATE
  GYRO_ODOMETER_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_gyro_odometer.toml")
hypha_add_test(gyro_odometer_step_test)

# A configuration the node refuses: exit 78, never restarted; the usage line: exit 2.
set(GYRO_ODOMETER_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_gyro_odometer.toml")
foreach(case IN ITEMS missing badvalue text unread malformed nofile)
  hypha_add_test(autoware_gyro_odometer_startup_${case} COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:autoware_gyro_odometer>
    -DCASE=${case}
    -DEXPECTED=78
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
    -DCONFIG=${GYRO_ODOMETER_CONFIG}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
endforeach()
hypha_add_test(autoware_gyro_odometer_startup_usage COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_gyro_odometer>
  -DCASE=usage
  -DEXPECTED=2
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${GYRO_ODOMETER_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
hypha_add_test(autoware_gyro_odometer_startup_runs COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_gyro_odometer>
  -DCASE=runs
  "-DEXPECTED=Process terminated due to timeout"
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${GYRO_ODOMETER_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
