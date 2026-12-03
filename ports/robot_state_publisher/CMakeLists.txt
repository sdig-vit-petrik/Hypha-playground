# robot_state_publisher: the ROS 1 robot_state_publisher as one triggered hypha::CycleNode,
# built against an installed Hypha SDK. The URDF is read with tinyxml2.
#
#   cmake -S ports/robot_state_publisher -B build/robot_state_publisher -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/robot_state_publisher && ctest --test-dir build/robot_state_publisher

cmake_minimum_required(VERSION 3.20)
project(robot_state_publisher VERSION 1.15.3 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")
find_package(tinyxml2 REQUIRED)
find_package(GTest REQUIRED)

# A Homebrew tinyxml2 is installed as @rpath/libtinyxml2.dylib in a directory that CMake counts as
# a system directory and leaves out of the RPATH, so the executables of the build tree would not
# start. Name its directory.
get_target_property(tinyxml2_library tinyxml2::tinyxml2 LOCATION)
if(tinyxml2_library)
  get_filename_component(tinyxml2_directory "${tinyxml2_library}" DIRECTORY)
  list(APPEND CMAKE_BUILD_RPATH "${tinyxml2_directory}")
endif()

add_library(robot_state_publisher_core STATIC
  src/urdf_model.cpp
  src/robot_state_publisher.cpp
  src/joint_state_listener.cpp)
target_include_directories(robot_state_publisher_core PUBLIC inc)
target_link_libraries(robot_state_publisher_core PUBLIC hypha_companions hypha::sdk tinyxml2::tinyxml2)
target_compile_features(robot_state_publisher_core PUBLIC cxx_std_23)
target_compile_options(robot_state_publisher_core PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(robot_state_publisher src/robot_state_publisher_node.cpp)
target_link_libraries(robot_state_publisher PRIVATE robot_state_publisher_core)
target_compile_options(robot_state_publisher PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS robot_state_publisher RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/robot_state_publisher")

enable_testing()

# The parameter files the tests write name the upstream URDFs of test/.
function(rsp_test name source)
  add_executable(${name} ${source})
  target_link_libraries(${name} PRIVATE robot_state_publisher_core GTest::gtest_main)
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(${name} PRIVATE
    RSP_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test"
    RSP_SHIPPED_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/robot_state_publisher.toml")
  hypha_add_test(${name})
endfunction()

# The URDF model that replaces urdfdom and kdl_parser, and the transforms of the tree.
rsp_test(urdf_model_test test/test_urdf_model.cpp)
rsp_test(robot_state_publisher_test test/test_robot_state_publisher.cpp)
# The step of the node, through the step harness.
rsp_test(robot_state_publisher_step_test test/test_robot_state_publisher_step.cpp)
# The node on the bus.
rsp_test(robot_state_publisher_bus_test test/test_robot_state_publisher_bus.cpp)
