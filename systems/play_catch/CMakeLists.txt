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
  src/catch_planner.cpp src/network.cpp src/flow_planner.cpp src/stroke.cpp src/guide.cpp src/heights.cpp)

# The world: MuJoCo, the kid and the sensors.
play_catch_library(play_catch_world src/plant.cpp src/kid.cpp src/sensors.cpp)
target_link_libraries(play_catch_world PUBLIC play_catch_core mujoco)

hypha_generate_messages(
  PACKAGE play_catch_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/msg"
  DEPENDS std_msgs geometry_msgs)

# The nodes: the world, what flies, and the view.
play_catch_library(play_catch_nodes src/messages.cpp src/catch_sim.cpp src/tracker.cpp src/planner.cpp src/estimator.cpp
  src/controller.cpp src/view.cpp)
target_link_libraries(play_catch_nodes PUBLIC play_catch_world play_catch_msgs)
foreach(node IN ITEMS "catch_sim catch_sim" "ball_tracker tracker" "catch_planner planner" "aircraft_estimator estimator" "aircraft_controller controller" "catch_view view")
  separate_arguments(node)
  list(GET node 0 program)
  list(GET node 1 source)
  hypha_add_node(${program} src/${source}_node.cpp)
  target_link_libraries(${program} PRIVATE play_catch_nodes)
  target_compile_options(${program} PRIVATE -Wall -Wextra -Wpedantic)
  install(TARGETS ${program} RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
endforeach()

install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/play_catch/config")
install(DIRECTORY model/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/play_catch/model")

enable_testing()

function(play_catch_program name)
  add_executable(${name} test/${name}.cpp)
  target_link_libraries(${name} PRIVATE play_catch_world)
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(${name} PRIVATE
    WORLD_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/world.toml" FLIGHT_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/flight.toml"
    FLOW_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/flow.toml" STROKE_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/stroke.toml"
    STROKE_WORLD_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/world_peg.toml")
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
play_catch_test(test_flow)
play_catch_test(test_stroke)
play_catch_test(test_heights)

play_catch_program(play_rallies)

# What the network is trained with (learn/README.md): a library for train.py, and programs.
add_library(play_catch_learn SHARED learn/learn.cpp)
set_target_properties(play_catch_world play_catch_core slung_load_aircraft slung_load_msgs PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(play_catch_learn PRIVATE play_catch_world)
target_compile_options(play_catch_learn PRIVATE -Wall -Wextra -Wpedantic)
foreach(name IN ITEMS search_motion play_tosses explore_throws)
  add_executable(${name} learn/${name}.cpp)
  target_link_libraries(${name} PRIVATE play_catch_world)
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(${name} PRIVATE SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
endforeach()

play_catch_test(test_nodes)
target_link_libraries(test_nodes PRIVATE play_catch_nodes)
target_compile_definitions(test_nodes PRIVATE CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")

# the game as deployed: it starts the programs itself
play_catch_program(test_rally_over_the_bus)
target_include_directories(test_rally_over_the_bus PRIVATE ../slung_load/test)
target_link_libraries(test_rally_over_the_bus PRIVATE play_catch_nodes GTest::gtest_main)
target_compile_definitions(test_rally_over_the_bus PRIVATE
  SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}" BINARY_DIR="$<TARGET_FILE_DIR:catch_sim>")
add_dependencies(test_rally_over_the_bus catch_sim ball_tracker catch_planner aircraft_estimator aircraft_controller)
hypha_add_test(test_rally_over_the_bus COMMAND test_rally_over_the_bus --gtest_filter=*.ThreeThrows)
hypha_add_test(test_flow_over_the_bus COMMAND test_rally_over_the_bus --gtest_filter=*.ThreeThrowsInOneMotion)
hypha_add_test(test_stroke_over_the_bus COMMAND test_rally_over_the_bus --gtest_filter=*.ThreeStrokes)
hypha_add_test(test_button_over_the_bus COMMAND test_rally_over_the_bus --gtest_filter=*.TheButton)

# scripts/build.sh runs the tests of a system by its label
get_property(tests DIRECTORY PROPERTY TESTS)
set_tests_properties(${tests} PROPERTIES LABELS play_catch)
