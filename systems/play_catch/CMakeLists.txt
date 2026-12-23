# play_catch: three aircraft with a net play ball with a kid. See README.md.
#
#   cmake -S systems/play_catch -B build/play_catch -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/play_catch && ctest --test-dir build/play_catch
#
# MuJoCo is built from its pinned source (FetchContent), and what a single aircraft needs comes from systems/slung_load.

cmake_minimum_required(VERSION 3.21)
project(play_catch VERSION 0.1.0 LANGUAGES C CXX)

include(GNUInstallDirs)
include(FetchContent)

find_package(hypha CONFIG REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(GTest REQUIRED)

set(MUJOCO_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(MUJOCO_BUILD_SIMULATE OFF CACHE BOOL "" FORCE)
set(MUJOCO_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(MUJOCO_TEST_PYTHON_UTIL OFF CACHE BOOL "" FORCE)
FetchContent_Declare(mujoco
  GIT_REPOSITORY https://github.com/google-deepmind/mujoco.git GIT_TAG 4.0.1 GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(mujoco)

include(../slung_load/aircraft.cmake)

function(play_catch_library name)
  add_library(${name} STATIC ${ARGN})
  target_include_directories(${name} PUBLIC inc)
  target_link_libraries(${name} PUBLIC slung_load_aircraft)
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
endfunction()

# What flies. It knows the values of the world's file, and nothing of the world itself.
play_catch_library(play_catch_core src/setup.cpp src/ball_tracker.cpp src/formation.cpp src/course.cpp src/aircraft_controller.cpp
  src/catch_planner.cpp)

# The world: MuJoCo, the kid and the sensors.
play_catch_library(play_catch_world src/plant.cpp src/kid.cpp src/sensors.cpp)
target_link_libraries(play_catch_world PUBLIC play_catch_core mujoco)

enable_testing()

function(play_catch_program name)
  add_executable(${name} test/${name}.cpp)
  target_link_libraries(${name} PRIVATE play_catch_world)
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(${name} PRIVATE
    WORLD_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/world.toml" FLIGHT_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/flight.toml")
endfunction()

function(play_catch_test name)
  play_catch_program(${name})
  target_link_libraries(${name} PRIVATE GTest::gtest_main)
  hypha_add_test(${name})
endfunction()

play_catch_test(test_world)
play_catch_test(test_ball_tracker)
play_catch_test(test_aircraft)
play_catch_test(test_rally)

play_catch_program(play_rallies)

# scripts/build.sh runs the tests of a system by its label
get_property(tests DIRECTORY PROPERTY TESTS)
set_tests_properties(${tests} PROPERTIES LABELS play_catch)
