# robot_localization: the ROS 1 extended Kalman filter as a hypha port, built against an
# installed Hypha SDK. Upstream: cra-ros-pkg/robot_localization, noetic-devel (see UPSTREAM.md).
#
#   cmake -S ports/robot_localization -B build/robot_localization -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/robot_localization && ctest --test-dir build/robot_localization

cmake_minimum_required(VERSION 3.20)
project(robot_localization VERSION 2.7.7 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Boost REQUIRED)
find_package(GTest REQUIRED)

# The filter core: the EKF and its base class. Logic files of upstream, unchanged except
# the edits of UPSTREAM.md. The angles header is a copy of the ROS angles package (BSD).
add_library(robot_localization_core STATIC
  src/ekf.cpp
  src/filter_base.cpp
  src/filter_utilities.cpp)
target_include_directories(robot_localization_core PUBLIC inc third_party/angles)
target_link_libraries(robot_localization_core PUBLIC Eigen3::Eigen Boost::headers)
target_compile_features(robot_localization_core PUBLIC cxx_std_23)
target_compile_options(robot_localization_core PRIVATE -Wall -Wextra -Wpedantic)

enable_testing()

add_executable(robot_localization_filter_base_test test/test_filter_base.cpp)
target_link_libraries(robot_localization_filter_base_test PRIVATE robot_localization_core GTest::gtest_main)
target_compile_options(robot_localization_filter_base_test PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME robot_localization_filter_base_test COMMAND robot_localization_filter_base_test)
