# slung_load: four aircraft carry a load on cables through a vertical loop. See README.md.
#
#   cmake -S systems/slung_load -B build/slung_load -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/slung_load && ctest --test-dir build/slung_load
#
# MuJoCo and acados are built from their pinned sources (FetchContent). The solver of the MPC is C that acados
# generated (solver/, made by tools/slung_load/export.py): building needs no Python.

cmake_minimum_required(VERSION 3.21)
project(slung_load VERSION 0.1.0 LANGUAGES C CXX)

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

# acados with its two linear-algebra libraries only. On an x86 BLASFEO finds the kernels of the machine that builds; on
# an ARM it has to be told, or it takes the ones in plain C.
if(CMAKE_SYSTEM_NAME STREQUAL "Darwin" AND CMAKE_SYSTEM_PROCESSOR STREQUAL "arm64")
  set(BLASFEO_TARGET ARMV8A_APPLE_M1 CACHE STRING "" FORCE)
elseif(CMAKE_SYSTEM_PROCESSOR STREQUAL "aarch64")
  set(BLASFEO_TARGET ARMV8A_ARM_CORTEX_A57 CACHE STRING "" FORCE)
endif()
set(BLASFEO_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_SHARED_LIBS OFF)
FetchContent_Declare(acados
  GIT_REPOSITORY https://github.com/acados/acados.git GIT_TAG v0.6.2 GIT_SHALLOW TRUE
  GIT_SUBMODULES external/blasfeo external/hpipm)
FetchContent_MakeAvailable(acados)
# One of BLASFEO's ARM kernels looks for this generated header among the sources.
file(COPY_FILE "${acados_BINARY_DIR}/external/blasfeo/include/blasfeo_target.h"
  "${acados_SOURCE_DIR}/external/blasfeo/include/blasfeo_target.h" ONLY_IF_DIFFERENT)

file(GLOB_RECURSE solver_sources CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/solver/*.c")
add_library(slung_load_solver STATIC ${solver_sources})
target_include_directories(slung_load_solver SYSTEM PUBLIC solver)
target_link_libraries(slung_load_solver PUBLIC acados)

include(aircraft.cmake)

# The algorithms, which know nothing of the bus: only their values come from a TOML file, which Hypha reads.
add_library(slung_load_core STATIC src/plan.cpp src/formation_mpc.cpp src/trajectory.cpp src/uav_controller.cpp
  src/formation_pilot.cpp src/cell_watch.cpp src/load_filter.cpp src/joint_filter.cpp src/whole_model.cpp src/whole_reference.cpp
  src/whole_design.cpp src/whole_law.cpp src/load_shape.cpp src/air.cpp src/hover_gain.cpp src/holding.cpp src/route.cpp src/tick_gatherer.cpp)
target_link_libraries(slung_load_core PUBLIC slung_load_aircraft PRIVATE slung_load_solver)
target_compile_options(slung_load_core PRIVATE -Wall -Wextra -Wpedantic)

# The world the nodes fly in: MuJoCo, and the cables and rotors on it.
add_library(slung_load_plant STATIC src/plant.cpp src/sensors.cpp)
target_link_libraries(slung_load_plant PUBLIC slung_load_core mujoco)
target_compile_options(slung_load_plant PRIVATE -Wall -Wextra -Wpedantic)

# What Foxglove draws: the transforms, the model and the paths of the load.
add_library(slung_load_view_core STATIC src/view.cpp)
target_link_libraries(slung_load_view_core PUBLIC slung_load_core slung_load_msgs)
target_compile_options(slung_load_view_core PRIVATE -Wall -Wextra -Wpedantic)
hypha_add_node(slung_load_view src/view_node.cpp)
target_link_libraries(slung_load_view PRIVATE slung_load_view_core)
target_compile_options(slung_load_view PRIVATE -Wall -Wextra -Wpedantic)

# The nodes: the world, the estimators of an aircraft and of the load, the controller of one aircraft, the MPC of all, and what they are to fly. Beside them the one
# controller of all, and what an aircraft has on board below it.
add_library(slung_load_nodes STATIC src/messages.cpp src/sim.cpp src/uav_estimator.cpp src/load_estimator.cpp
  src/uav.cpp src/mpc.cpp src/mission.cpp src/orders.cpp src/supervisor.cpp
  src/formation_controller.cpp src/uav_onboard.cpp)
target_link_libraries(slung_load_nodes PUBLIC slung_load_plant slung_load_msgs)
target_compile_options(slung_load_nodes PRIVATE -Wall -Wextra -Wpedantic)
foreach(node IN ITEMS "slung_load_sim sim" "uav_estimator uav_estimator" "load_estimator load_estimator" "uav_controller uav" "formation_mpc mpc" "flight_supervisor supervisor" "slung_load_mission mission"
    "formation_controller formation_controller" "uav_onboard uav_onboard")
  separate_arguments(node)
  list(GET node 0 program)
  list(GET node 1 source)
  hypha_add_node(${program} src/${source}_node.cpp)
  target_link_libraries(${program} PRIVATE slung_load_nodes)
  target_compile_options(${program} PRIVATE -Wall -Wextra -Wpedantic)
endforeach()

# The designs of that controller are made before the first flight, or by it if they are not there.
add_executable(whole_designs src/whole_designs.cpp)
target_link_libraries(whole_designs PRIVATE slung_load_core)
target_compile_options(whole_designs PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS slung_load_view slung_load_sim uav_estimator load_estimator uav_controller formation_mpc flight_supervisor slung_load_mission
  formation_controller uav_onboard whole_designs
  RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/slung_load/config")
install(DIRECTORY model/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/slung_load/model")
install(DIRECTORY data/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/slung_load/data")

enable_testing()

function(slung_load_flying name)  # a program that flies in one process
  add_executable(${name} test/${name}.cpp)
  target_link_libraries(${name} PRIVATE slung_load_plant)
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(${name} PRIVATE
    VEHICLE_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/vehicle.toml"
    GRAND_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/grand.toml"
    MODEL_FILE="${CMAKE_CURRENT_SOURCE_DIR}/model/formation.xml"
    LOOP_PLAN="${CMAKE_CURRENT_SOURCE_DIR}/data/loop_plan.csv"
    BACK_PLAN="${CMAKE_CURRENT_SOURCE_DIR}/data/back_plan.csv"
    GOLDEN_SOLVE="${CMAKE_CURRENT_SOURCE_DIR}/test/golden_solve.csv"
    GOLDEN_MOTION="${CMAKE_CURRENT_SOURCE_DIR}/test/golden_motion.csv")
endfunction()

function(slung_load_test name)
  slung_load_flying(${name})
  target_link_libraries(${name} PRIVATE GTest::gtest_main)
  hypha_add_test(${name})
endfunction()

slung_load_flying(fly_seeds)

slung_load_test(test_formation_mpc)
slung_load_test(test_uav)
slung_load_test(test_plant)
slung_load_test(test_air)
slung_load_test(test_registry)
slung_load_test(test_holding)
slung_load_test(test_route)
slung_load_test(test_load_shape)
slung_load_test(test_flight)
slung_load_test(test_filters)
slung_load_test(test_whole)

add_executable(test_view test/test_view.cpp)
target_link_libraries(test_view PRIVATE slung_load_view_core GTest::gtest_main)
target_compile_options(test_view PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(test_view PRIVATE
  VIEW_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/slung_load_view.toml"
  LOOP_PLAN="${CMAKE_CURRENT_SOURCE_DIR}/data/loop_plan.csv")
hypha_add_test(test_view)

foreach(name IN ITEMS test_nodes test_whole_nodes)
  add_executable(${name} test/${name}.cpp)
  target_link_libraries(${name} PRIVATE slung_load_nodes GTest::gtest_main)
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(${name} PRIVATE
    CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config"
    MODEL_FILE="${CMAKE_CURRENT_SOURCE_DIR}/model/formation.xml"
    DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data")
  hypha_add_test(${name})
endforeach()

# the flight as deployed: it starts the programs itself
add_executable(test_flight_over_the_bus test/test_flight_over_the_bus.cpp)
target_link_libraries(test_flight_over_the_bus PRIVATE slung_load_nodes GTest::gtest_main)
target_compile_options(test_flight_over_the_bus PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(test_flight_over_the_bus PRIVATE
  SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
  SIM_BINARY="$<TARGET_FILE:slung_load_sim>"
  UAV_ESTIMATOR_BINARY="$<TARGET_FILE:uav_estimator>"
  LOAD_ESTIMATOR_BINARY="$<TARGET_FILE:load_estimator>"
  UAV_BINARY="$<TARGET_FILE:uav_controller>"
  MPC_BINARY="$<TARGET_FILE:formation_mpc>"
  SUPERVISOR_BINARY="$<TARGET_FILE:flight_supervisor>"
  MISSION_BINARY="$<TARGET_FILE:slung_load_mission>"
  FORMATION_CONTROLLER_BINARY="$<TARGET_FILE:formation_controller>"
  UAV_ONBOARD_BINARY="$<TARGET_FILE:uav_onboard>")
add_dependencies(test_flight_over_the_bus slung_load_sim uav_estimator load_estimator uav_controller formation_mpc flight_supervisor slung_load_mission
  formation_controller uav_onboard)
hypha_add_test(test_flight_over_the_bus COMMAND test_flight_over_the_bus --gtest_filter=*.TheLoop)
hypha_add_test(test_crash_over_the_bus COMMAND test_flight_over_the_bus --gtest_filter=*.TheLoopWithoutAnMpcFromTheTopOn)
# with one controller: its designs take minutes the first time, so they are made before
hypha_add_test(whole_designs_are_made COMMAND whole_designs "${CMAKE_CURRENT_SOURCE_DIR}/config/vehicle.toml" "${CMAKE_CURRENT_SOURCE_DIR}/data/loop_free_plan.csv")
hypha_add_test(test_whole_over_the_bus COMMAND test_flight_over_the_bus --gtest_filter=*.TheLoopUnderOneControllerWhileACableBreaks)
hypha_add_test(test_whole_crash_over_the_bus COMMAND test_flight_over_the_bus --gtest_filter=*.TheLoopWithoutItsOneControllerFromTheTopOn)
set_tests_properties(whole_designs_are_made PROPERTIES FIXTURES_SETUP whole_designs)
set_tests_properties(test_whole_over_the_bus test_whole_crash_over_the_bus PROPERTIES FIXTURES_REQUIRED whole_designs)

# scripts/build.sh runs the tests of a system by its label
get_property(tests DIRECTORY PROPERTY TESTS)
set_tests_properties(${tests} PROPERTIES LABELS slung_load)

# The laws that are compared on the bench of lab/ (lab/README.md); not built by default.
option(SLUNG_LOAD_LAB "build the laws of lab/" OFF)
if(SLUNG_LOAD_LAB)
  file(GLOB duels CONFIGURE_DEPENDS lab/duel_*.cpp lab/piano_*.cpp)
  foreach(source ${duels})
    get_filename_component(name ${source} NAME_WE)
    add_executable(${name} ${source})
    target_link_libraries(${name} PRIVATE slung_load_plant)
    target_compile_options(${name} PRIVATE -Wall -Wextra)
    target_compile_definitions(${name} PRIVATE GRAND_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/grand.toml"
      VEHICLE_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/vehicle.toml" MODEL_FILE="${CMAKE_CURRENT_SOURCE_DIR}/model/formation.xml"
      LOOP_WIDE="${CMAKE_CURRENT_SOURCE_DIR}/data/loop_wide_plan.csv" HOVER_WIDE="${CMAKE_CURRENT_SOURCE_DIR}/lab/hover_wide.csv"
      LOOP_FREE="${CMAKE_CURRENT_SOURCE_DIR}/data/loop_free_plan.csv" HOVER_FREE="${CMAKE_CURRENT_SOURCE_DIR}/lab/hover_free.csv"
      LOOP_PLAN="${CMAKE_CURRENT_SOURCE_DIR}/data/loop_plan.csv" BACK_PLAN="${CMAKE_CURRENT_SOURCE_DIR}/data/back_plan.csv")
  endforeach()
endif()
