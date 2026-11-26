# twist_mux: a hypha::ApplicationNode that selects one velocity input by priority, built
# against an installed Hypha SDK:
#
#   cmake -S ports/twist_mux -B build/twist_mux -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/twist_mux && ctest --test-dir build/twist_mux

cmake_minimum_required(VERSION 3.20)
project(twist_mux VERSION 3.1.3 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
find_package(GTest REQUIRED)

add_library(twist_mux_node src/twist_mux.cpp)
target_include_directories(twist_mux_node PUBLIC inc)
target_link_libraries(twist_mux_node PUBLIC hypha::sdk)
target_compile_features(twist_mux_node PRIVATE cxx_std_23)
target_compile_options(twist_mux_node PRIVATE -Wall -Wextra -Wpedantic)

add_executable(twist_mux src/twist_mux_node.cpp)
target_link_libraries(twist_mux PRIVATE twist_mux_node hypha::sdk)
target_compile_features(twist_mux PRIVATE cxx_std_23)
target_compile_options(twist_mux PRIVATE -Wall -Wextra -Wpedantic)

# The SDK is a shared library, so an installed binary has to find it.
if(TARGET hypha::ffi)
  get_target_property(HYPHA_FFI_LIBRARY hypha::ffi IMPORTED_LOCATION)
  if(HYPHA_FFI_LIBRARY)
    get_filename_component(HYPHA_FFI_LIBRARY_DIR "${HYPHA_FFI_LIBRARY}" DIRECTORY)
    set_target_properties(twist_mux PROPERTIES INSTALL_RPATH "${HYPHA_FFI_LIBRARY_DIR}")
  endif()
endif()

install(TARGETS twist_mux RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/twist_mux")

enable_testing()

# The bus test: the node runs in the test process beside a client node (upstream
# test/system_blackbox.py, re-expressed).
add_executable(twist_mux_test test/twist_mux_test.cpp)
target_link_libraries(twist_mux_test PRIVATE twist_mux_node hypha::sdk GTest::gtest_main)
target_compile_features(twist_mux_test PRIVATE cxx_std_23)
target_compile_options(twist_mux_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(twist_mux_test PRIVATE
  TWIST_MUX_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/twist_mux_test.toml"
  TWIST_MUX_SINGLE_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/twist_mux_single.toml")
hypha_add_test(twist_mux_test)
