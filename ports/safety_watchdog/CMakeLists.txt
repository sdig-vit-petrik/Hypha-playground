# safety_watchdog: a supervisor of the nodes of a bus that locks twist_mux, as one rate
# hypha::CycleNode, built against an installed Hypha SDK.
#
#   cmake -S ports/safety_watchdog -B build/safety_watchdog -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/safety_watchdog && ctest --test-dir build/safety_watchdog

cmake_minimum_required(VERSION 3.20)
project(safety_watchdog VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")
find_package(GTest REQUIRED)

add_library(safety_watchdog_core STATIC src/safety_watchdog.cpp)
target_include_directories(safety_watchdog_core PUBLIC inc)
target_link_libraries(safety_watchdog_core PUBLIC hypha_companions hypha::sdk)
target_compile_features(safety_watchdog_core PUBLIC cxx_std_23)
target_compile_options(safety_watchdog_core PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(safety_watchdog src/safety_watchdog_node.cpp)
target_link_libraries(safety_watchdog PRIVATE safety_watchdog_core)
target_compile_options(safety_watchdog PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS safety_watchdog RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/safety_watchdog")

enable_testing()

function(safety_watchdog_test name source)
  add_executable(${name} ${source})
  target_link_libraries(${name} PRIVATE safety_watchdog_core GTest::gtest_main)
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(${name} PRIVATE
    SAFETY_WATCHDOG_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/safety_watchdog_test.toml"
    SAFETY_WATCHDOG_SHIPPED_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/safety_watchdog.toml")
  hypha_add_test(${name})
endfunction()

safety_watchdog_test(safety_watchdog_step_test test/test_safety_watchdog_step.cpp)
safety_watchdog_test(safety_watchdog_bus_test test/test_safety_watchdog_bus.cpp)
# the bus test hosts twist_mux (its source, from the port beside this one) and runs the watchdog binary as a process
target_sources(safety_watchdog_bus_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../twist_mux/src/twist_mux.cpp")
target_include_directories(safety_watchdog_bus_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../twist_mux/inc")
target_compile_definitions(safety_watchdog_bus_test PRIVATE
  SAFETY_WATCHDOG_BUS_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/safety_watchdog_bus.toml"
  SAFETY_WATCHDOG_PROCESS_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/safety_watchdog_process.toml"
  SAFETY_WATCHDOG_EXE="$<TARGET_FILE:safety_watchdog>")
add_dependencies(safety_watchdog_bus_test safety_watchdog)
