# hypha_companions: the header-only library the ports share (hypha_companions.cmake says what it holds and how a
# port uses it), and its tests, built against an installed Hypha SDK.
#
#   cmake -S ports/hypha_companions -B build/hypha_companions -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/hypha_companions && ctest --test-dir build/hypha_companions

cmake_minimum_required(VERSION 3.20)
project(hypha_companions VERSION 0.1.0 LANGUAGES CXX)

find_package(hypha CONFIG REQUIRED)
find_package(GTest REQUIRED)

include("${CMAKE_CURRENT_SOURCE_DIR}/hypha_companions.cmake")

enable_testing()

set(warnings -Wall -Wextra -Wpedantic)

# Each header compiles on its own, first in its unit.
file(GLOB_RECURSE headers RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/include" CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/include/*.h")
list(APPEND headers sensor_msgs/point_cloud2_iterator.h sensor_msgs/image_encodings.h sensor_msgs/distortion_models.h)
set(units)
foreach(header IN LISTS headers)
  string(MAKE_C_IDENTIFIER "${header}" unit)
  set(unit "${CMAKE_CURRENT_BINARY_DIR}/header_units/${unit}.cpp")
  file(CONFIGURE OUTPUT "${unit}" CONTENT "#include <${header}>\n")
  list(APPEND units "${unit}")
endforeach()
add_library(hypha_companions_headers OBJECT ${units})
target_link_libraries(hypha_companions_headers PRIVATE hypha_companions hypha::sdk hypha::testing_mcap)
target_compile_options(hypha_companions_headers PRIVATE ${warnings})

add_executable(hypha_companions_test
  test/test_camera_info.cpp
  test/test_cycle_timer.cpp
  test/test_diagnostic_updater.cpp
  test/test_diagnostic_updater_state.cpp
  test/test_handover.cpp
  test/test_node_state.cpp
  test/test_point_cloud2_unaligned.cpp
  test/test_sensor_msgs_companions.cpp
  test/test_tf_buffer_core.cpp
  test/test_tf_ports.cpp
  test/test_tf_replay.cpp
  test/test_worker_stop.cpp)
target_link_libraries(hypha_companions_test PRIVATE hypha_companions hypha::sdk hypha::testing_mcap GTest::gtest_main)
target_compile_options(hypha_companions_test PRIVATE ${warnings})
target_compile_definitions(hypha_companions_test PRIVATE
  HYPHA_NO_LOGGING HYPHA_COMPANIONS_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
add_dependencies(hypha_companions_test hypha_companions_headers)
hypha_add_test(hypha_companions_test)

# A mutable iterator's field passed to printf must stop the build, not print garbage: clang refuses a non-trivial
# type through varargs, g++ the UnalignedRef where %f wants a double.
add_library(unaligned_ref_not_varargs OBJECT EXCLUDE_FROM_ALL test/unaligned_ref_not_varargs.cpp)
target_link_libraries(unaligned_ref_not_varargs PRIVATE hypha_companions hypha::sdk)
add_test(NAME unaligned_ref_through_printf_is_refused
  COMMAND ${CMAKE_COMMAND} --build ${CMAKE_BINARY_DIR} --target unaligned_ref_not_varargs)
set_tests_properties(unaligned_ref_through_printf_is_refused PROPERTIES
  PASS_REGULAR_EXPRESSION "non-trivial|non-trivially|has type [^\n]*UnalignedRef")
