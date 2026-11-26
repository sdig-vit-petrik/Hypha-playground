# hesai_lidar: the driver's message package and the hand-over from the vendor SDK's
# threads, built against an installed Hypha SDK. The vendor SDK is not in this build:
# it does not compile on macOS arm64 (UPSTREAM.md, "SDK build on macOS").
#
#   cmake -S ports/hesai_lidar -B build/hesai_lidar -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/hesai_lidar && ctest --test-dir build/hesai_lidar

cmake_minimum_required(VERSION 3.20)
project(hesai_lidar VERSION 0.1.0 LANGUAGES CXX)

find_package(hypha CONFIG REQUIRED)
find_package(GTest REQUIRED)
find_package(Threads REQUIRED)

# The driver's own messages, copied unchanged from upstream msg/. The package keeps the
# ROS 1 name, so the headers stay at hesai_ros_driver/<Name>.h.
hypha_generate_messages(
  PACKAGE hesai_ros_driver
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/msg"
  DEPENDS std_msgs)

enable_testing()

add_executable(hesai_messages_test test/test_messages.cpp)
target_link_libraries(hesai_messages_test PRIVATE hesai_ros_driver hypha::sdk GTest::gtest_main)
target_compile_features(hesai_messages_test PRIVATE cxx_std_23)
target_compile_options(hesai_messages_test PRIVATE -Wall -Wextra -Wpedantic)
hypha_add_test(hesai_messages_test)

add_executable(hesai_handover_test test/test_handover.cpp)
target_include_directories(hesai_handover_test PRIVATE inc)
target_link_libraries(hesai_handover_test PRIVATE Threads::Threads GTest::gtest_main)
target_compile_features(hesai_handover_test PRIVATE cxx_std_23)
target_compile_options(hesai_handover_test PRIVATE -Wall -Wextra -Wpedantic)
hypha_add_test(hesai_handover_test)
