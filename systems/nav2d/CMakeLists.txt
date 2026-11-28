# nav2d: the 2D navigation stack as one system: its mission node, a stand-in for map_server where that cannot be
# built, and the McapReplay regression test of the nodes over a recorded mission. The nodes themselves are the
# ports; this project builds their libraries for the test (not their executables, nor their own tests: run
# ctest with -R '^nav2d_').
#
#   cmake -S systems/nav2d -B build/nav2d -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/nav2d && ctest --test-dir build/nav2d -R '^nav2d_'
#
# Each directory finds the SDK for itself: a second find_package(hypha) in one scope is an error, so
# this file finds nothing.

cmake_minimum_required(VERSION 3.20)
project(nav2d VERSION 0.1.0 LANGUAGES CXX)

enable_testing()

# the libraries of the nodes under test; map_server is not here (amcl has its message, map_server_msgs, too)
foreach(port amcl move_base twist_mux safety_watchdog)
  add_subdirectory(../../ports/${port} ${CMAKE_CURRENT_BINARY_DIR}/ports/${port} EXCLUDE_FROM_ALL)
endforeach()

add_subdirectory(app)
add_subdirectory(test)
