# hello_cycle: one hypha::CycleNode at a fixed rate, built against an installed Hypha SDK.
#
#   cmake -S ports/hello_cycle -B build/hello_cycle -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/hello_cycle && ctest --test-dir build/hello_cycle

cmake_minimum_required(VERSION 3.20)
project(hello_cycle VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
find_package(GTest REQUIRED)

add_executable(hello_cycle src/hello_cycle.cpp)
target_include_directories(hello_cycle PRIVATE inc)
target_link_libraries(hello_cycle PRIVATE hypha::sdk)
target_compile_features(hello_cycle PRIVATE cxx_std_23)
target_compile_options(hello_cycle PRIVATE -Wall -Wextra -Wpedantic)

# The SDK is a shared library, so an installed binary has to find it.
if(TARGET hypha::ffi)
  get_target_property(HYPHA_FFI_LIBRARY hypha::ffi IMPORTED_LOCATION)
  if(HYPHA_FFI_LIBRARY)
    get_filename_component(HYPHA_FFI_LIBRARY_DIR "${HYPHA_FFI_LIBRARY}" DIRECTORY)
    set_target_properties(hello_cycle PROPERTIES INSTALL_RPATH "${HYPHA_FFI_LIBRARY_DIR}")
  endif()
endif()

install(TARGETS hello_cycle RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/hello_cycle")

enable_testing()

add_executable(hello_cycle_step_test test/test_hello_cycle_step.cpp)
target_include_directories(hello_cycle_step_test PRIVATE inc)
target_link_libraries(hello_cycle_step_test PRIVATE hypha::sdk GTest::gtest_main)
target_compile_features(hello_cycle_step_test PRIVATE cxx_std_23)
target_compile_options(hello_cycle_step_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(hello_cycle_step_test PRIVATE
  HELLO_CYCLE_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/hello_cycle_test.toml")
hypha_add_test(hello_cycle_step_test)
