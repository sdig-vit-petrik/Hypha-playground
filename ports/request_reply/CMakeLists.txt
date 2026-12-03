# request_reply: request and reply on two topics, the pattern that replaces a ROS service here (Hypha #552).
# The header inc/request_reply/request_reply.h is the pattern; the ports that serve or call include it from
# ../request_reply/inc. Its test checks the rules of the pattern, on a step harness and on the bus.
#
#   cmake -S ports/request_reply -B build/request_reply -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/request_reply && ctest --test-dir build/request_reply

cmake_minimum_required(VERSION 3.20)
project(request_reply VERSION 0.1.0 LANGUAGES CXX)

find_package(hypha CONFIG REQUIRED)
find_package(GTest REQUIRED)

enable_testing()

add_executable(request_reply_test test/test_request_reply.cpp)
target_include_directories(request_reply_test PRIVATE inc)
target_link_libraries(request_reply_test PRIVATE hypha::sdk GTest::gtest_main)
target_compile_features(request_reply_test PRIVATE cxx_std_23)
target_compile_options(request_reply_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(request_reply_test PRIVATE
  REQUEST_REPLY_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/request_reply_test.toml"
  REQUEST_REPLY_UNTIMED_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/request_reply_untimed.toml")
hypha_add_test(request_reply_test)
