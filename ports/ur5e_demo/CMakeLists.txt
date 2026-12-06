# ur5e_demo: a UR5e on the Hypha bus, from three libraries and two small nodes.
#
#   ur5e_sim      MuJoCo, the UR5e of mujoco_menagerie: the plant, and /clock, at 1 kHz
#   ur5e_control  KDL (inverse kinematics) and Ruckig (jerk-limited trajectories): the
#                 controller, which visits Cartesian waypoints
#
# With ports/robot_state_publisher for the TF of the arm, and Foxglove (hypha foxglove) for the
# 3D view. MuJoCo and Ruckig are built from their pinned sources (FetchContent), KDL is the
# system's (orocos-kdl, found by pkg-config); the model is fetched by scripts/fetch-vendor.sh.
#
#   cmake -S ports/ur5e_demo -B build/ur5e_demo -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/ur5e_demo && ctest --test-dir build/ur5e_demo

cmake_minimum_required(VERSION 3.20)
project(ur5e_demo VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)
include(FetchContent)

find_package(hypha CONFIG REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")
find_package(GTest REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(KDL REQUIRED IMPORTED_TARGET orocos_kdl)

# The UR5e of mujoco_menagerie (BSD-3-Clause, see UPSTREAM.md), fetched by scripts/fetch-vendor.sh.
set(UR5E_MODEL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../.upstream/ur5e_demo/mujoco_menagerie/universal_robots_ur5e"
    CACHE PATH "The directory of ur5e.xml of mujoco_menagerie")
if(NOT EXISTS "${UR5E_MODEL_DIR}/ur5e.xml")
  message(FATAL_ERROR "ur5e_demo: no ${UR5E_MODEL_DIR}/ur5e.xml; run scripts/fetch-vendor.sh")
endif()

# MuJoCo and Ruckig, at the tags the port was written against: the physics and the jerk-limited
# trajectories are theirs, and a tag is what a run reproduces.
set(MUJOCO_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(MUJOCO_BUILD_SIMULATE OFF CACHE BOOL "" FORCE)
set(MUJOCO_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(MUJOCO_TEST_PYTHON_UTIL OFF CACHE BOOL "" FORCE)
set(BUILD_CLOUD_CLIENT OFF CACHE BOOL "" FORCE)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(BUILD_PYTHON_MODULE OFF CACHE BOOL "" FORCE)
FetchContent_Declare(mujoco
  GIT_REPOSITORY https://github.com/google-deepmind/mujoco.git GIT_TAG 4.0.1 GIT_SHALLOW TRUE)
FetchContent_Declare(ruckig
  GIT_REPOSITORY https://github.com/pantor/ruckig.git GIT_TAG v0.9.2 GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(mujoco ruckig)

# The service of the controller that no standard package has: a pose of the tool, answered.
hypha_generate_messages(
  PACKAGE ur5e_demo_msgs
  SRV_DIR "${CMAKE_CURRENT_SOURCE_DIR}/srv"
  DEPENDS geometry_msgs)

# The kinematics, over KDL: forward and inverse, from the chain of the parameter file.
add_library(ur5e_kinematics STATIC src/kinematics.cpp)
target_include_directories(ur5e_kinematics PUBLIC inc)
target_link_libraries(ur5e_kinematics PUBLIC hypha::sdk PkgConfig::KDL)
target_compile_features(ur5e_kinematics PUBLIC cxx_std_23)
target_compile_options(ur5e_kinematics PRIVATE -Wall -Wextra -Wpedantic)

add_library(ur5e_control_core STATIC src/ur5e_control.cpp)
# the services as request and reply topics (the header the ports share)
target_include_directories(ur5e_control_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../request_reply/inc)
target_link_libraries(ur5e_control_core PUBLIC hypha_companions ur5e_kinematics ruckig::ruckig ur5e_demo_msgs)
target_compile_options(ur5e_control_core PRIVATE -Wall -Wextra -Wpedantic)

add_library(ur5e_sim_core STATIC src/ur5e_sim.cpp)
target_include_directories(ur5e_sim_core PUBLIC inc)
target_link_libraries(ur5e_sim_core PUBLIC hypha::sdk mujoco)
target_compile_features(ur5e_sim_core PUBLIC cxx_std_23)
target_compile_options(ur5e_sim_core PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(ur5e_sim src/ur5e_sim_node.cpp)
target_link_libraries(ur5e_sim PRIVATE ur5e_sim_core)
target_compile_options(ur5e_sim PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(ur5e_control src/ur5e_control_node.cpp)
target_link_libraries(ur5e_control PRIVATE ur5e_control_core)
target_compile_options(ur5e_control PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS ur5e_sim ur5e_control RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/ur5e_demo/config")
install(DIRECTORY model/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/ur5e_demo/model")

enable_testing()

# The tests. The kinematics are checked against MuJoCo's own (test/golden_kinematics.toml).
function(ur5e_test name source)
  add_executable(${name} ${source})
  target_link_libraries(${name} PRIVATE ur5e_control_core ur5e_sim_core GTest::gtest_main)
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(${name} PRIVATE
    UR5E_KINEMATICS_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/kinematics_test.toml"
    UR5E_SIM_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/ur5e_sim.toml"
    UR5E_CONTROL_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/ur5e_control.toml"
    UR5E_SIM_BINARY="$<TARGET_FILE:ur5e_sim>")
  hypha_add_test(${name})
endfunction()

ur5e_test(kinematics_test test/test_kinematics.cpp)
ur5e_test(ur5e_control_step_test test/test_ur5e_control_step.cpp)
ur5e_test(ur5e_sim_step_test test/test_ur5e_sim_step.cpp)
ur5e_test(ur5e_closed_loop_test test/test_ur5e_closed_loop.cpp)

# The McapReplay regression test: each node on the recorded inputs of the closed loop (fixtures/closed_loop.mcap,
# made by launch/record.sh), what it sends compared with what the loop recorded.
ur5e_test(ur5e_replay_test test/test_ur5e_replay.cpp)
target_link_libraries(ur5e_replay_test PRIVATE hypha::testing_mcap)
target_compile_definitions(ur5e_replay_test PRIVATE
  UR5E_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/fixtures/closed_loop.mcap")
