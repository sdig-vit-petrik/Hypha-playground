# diagnostic_aggregator: the aggregator node of ROS diagnostics and its analyzers, built against
# an installed Hypha SDK.
#
#   cmake -S ports/diagnostic_aggregator -B build/diagnostic_aggregator -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/diagnostic_aggregator && ctest --test-dir build/diagnostic_aggregator

cmake_minimum_required(VERSION 3.20)
project(diagnostic_aggregator VERSION 1.12.1 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
find_package(Boost REQUIRED COMPONENTS regex)
find_package(GTest REQUIRED)

add_library(diagnostic_aggregator
  src/status_item.cpp
  src/analyzer_group.cpp
  src/generic_analyzer.cpp
  src/discard_analyzer.cpp
  src/downgrade_analyzer.cpp
  src/ignore_analyzer.cpp
  src/aggregator.cpp)
target_include_directories(diagnostic_aggregator PUBLIC inc)
target_link_libraries(diagnostic_aggregator PUBLIC hypha::sdk Boost::regex)
target_compile_features(diagnostic_aggregator PUBLIC cxx_std_23)
target_compile_options(diagnostic_aggregator PRIVATE -Wall -Wextra -Wpedantic)

add_executable(aggregator_node src/aggregator_node.cpp)
target_link_libraries(aggregator_node PRIVATE diagnostic_aggregator)
target_compile_features(aggregator_node PRIVATE cxx_std_23)
target_compile_options(aggregator_node PRIVATE -Wall -Wextra -Wpedantic)

# The SDK is a shared library, so an installed binary has to find it.
if(TARGET hypha::ffi)
  get_target_property(HYPHA_FFI_LIBRARY hypha::ffi IMPORTED_LOCATION)
  if(HYPHA_FFI_LIBRARY)
    get_filename_component(HYPHA_FFI_LIBRARY_DIR "${HYPHA_FFI_LIBRARY}" DIRECTORY)
    set_target_properties(aggregator_node PROPERTIES INSTALL_RPATH "${HYPHA_FFI_LIBRARY_DIR}")
  endif()
endif()

install(TARGETS aggregator_node RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/diagnostic_aggregator")

enable_testing()

# A bus peer for the run of aggregator_node: the input of diag_pub.py (not a test).
add_executable(diagnostics_probe test/diagnostics_probe.cpp)
target_link_libraries(diagnostics_probe PRIVATE hypha::sdk)
target_compile_features(diagnostics_probe PRIVATE cxx_std_23)

# The upstream tests, one executable each (see the test folder).
set(DIAGNOSTIC_AGGREGATOR_TESTS
  aggregator_test
  expected_stale_test
  multiple_match_test
  discard_stale_test
  analyzer_loader_test)
foreach(test IN LISTS DIAGNOSTIC_AGGREGATOR_TESTS)
  add_executable(${test} test/${test}.cpp)
  target_link_libraries(${test} PRIVATE diagnostic_aggregator GTest::gtest_main)
  target_compile_features(${test} PRIVATE cxx_std_23)
  target_compile_options(${test} PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(${test} PRIVATE
    DIAGNOSTIC_AGGREGATOR_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/${test}.toml")
  hypha_add_test(${test})
endforeach()
