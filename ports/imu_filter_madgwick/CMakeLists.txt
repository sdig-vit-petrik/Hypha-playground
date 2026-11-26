# imu_filter_madgwick: the Madgwick IMU filter (ROS 1 package imu_filter_madgwick) as one
# hypha triggered cycle, built against an installed Hypha SDK.
#
#   cmake -S ports/imu_filter_madgwick -B build/imu_filter_madgwick -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/imu_filter_madgwick && ctest --test-dir build/imu_filter_madgwick

cmake_minimum_required(VERSION 3.20)
project(imu_filter_madgwick VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
find_package(GTest REQUIRED)

# The filter, the node class and the stateless orientation. third_party holds the tf2
# LinearMath headers (see UPSTREAM.md).
add_library(imu_filter STATIC
  src/imu_filter.cpp
  src/imu_filter_ros.cpp
  src/stateless_orientation.cpp)
target_include_directories(imu_filter PUBLIC inc third_party)
target_link_libraries(imu_filter PUBLIC hypha::sdk)
target_compile_features(imu_filter PUBLIC cxx_std_23)
target_compile_options(imu_filter PRIVATE -Wall -Wextra -Wpedantic)

add_executable(imu_filter_node src/imu_filter_node.cpp)
target_link_libraries(imu_filter_node PRIVATE imu_filter)
target_compile_features(imu_filter_node PRIVATE cxx_std_23)
target_compile_options(imu_filter_node PRIVATE -Wall -Wextra -Wpedantic)

# The SDK is a shared library, so an installed binary has to find it.
if(TARGET hypha::ffi)
  get_target_property(HYPHA_FFI_LIBRARY hypha::ffi IMPORTED_LOCATION)
  if(HYPHA_FFI_LIBRARY)
    get_filename_component(HYPHA_FFI_LIBRARY_DIR "${HYPHA_FFI_LIBRARY}" DIRECTORY)
    set_target_properties(imu_filter_node PROPERTIES INSTALL_RPATH "${HYPHA_FFI_LIBRARY_DIR}")
  endif()
endif()

install(TARGETS imu_filter_node RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/imu_filter_madgwick")

enable_testing()

# The upstream gtests of the filter and of the stateless orientation, unchanged.
add_executable(imu_filter_madgwick_test
  test/stateless_orientation_test.cpp
  test/madgwick_test.cpp)
target_link_libraries(imu_filter_madgwick_test PRIVATE imu_filter GTest::gtest)
target_compile_features(imu_filter_madgwick_test PRIVATE cxx_std_23)
hypha_add_test(imu_filter_madgwick_test)

# The step of the node, through the step harness.
add_executable(imu_filter_ros_step_test test/imu_filter_ros_step_test.cpp)
target_link_libraries(imu_filter_ros_step_test PRIVATE imu_filter GTest::gtest_main)
target_compile_features(imu_filter_ros_step_test PRIVATE cxx_std_23)
target_compile_options(imu_filter_ros_step_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(imu_filter_ros_step_test PRIVATE
  IMU_FILTER_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/imu_filter_madgwick_test.toml")
hypha_add_test(imu_filter_ros_step_test)
