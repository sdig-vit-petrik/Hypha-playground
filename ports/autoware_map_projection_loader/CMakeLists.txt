# autoware_map_projection_loader: the map projection loader of Autoware (autoware_map_projection_loader of autoware_core) as a hypha cycle,
# built against an installed Hypha SDK. yaml-cpp (the system's) reads the file.
#
#   cmake -S ports/autoware_map_projection_loader -B build/autoware_map_projection_loader -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/autoware_map_projection_loader && ctest --test-dir build/autoware_map_projection_loader

cmake_minimum_required(VERSION 3.20)
project(autoware_map_projection_loader VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(GTest REQUIRED)

# The message, from directories that the ports share (one build may hold them all: systems/autoware).
if(NOT TARGET geographic_msgs)
  hypha_generate_messages(PACKAGE geographic_msgs MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../geographic_msgs/msg")
endif()
if(NOT TARGET autoware_map_msgs)
  hypha_generate_messages(
    PACKAGE autoware_map_msgs
    MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../autoware_map_msgs/msg"
    DEPENDS geographic_msgs)
endif()
hypha_generate_ros2_headers(loader_ros2_headers PACKAGES geographic_msgs autoware_map_msgs)

# The core: the projection of a map_projector_info.yaml.
add_library(loader_core STATIC src/map_projection_loader.cpp)
target_include_directories(loader_core PUBLIC include)
target_link_libraries(loader_core PUBLIC loader_ros2_headers hypha::sdk yaml-cpp::yaml-cpp)
target_compile_features(loader_core PUBLIC cxx_std_23)
target_compile_options(loader_core PRIVATE -Wall -Wextra -Wpedantic)

# The node: the cycle, and the process.
add_library(loader_node STATIC src/map_projection_loader_node.cpp)
target_include_directories(loader_node PUBLIC inc)
target_link_libraries(loader_node PUBLIC loader_core hypha::sdk)
target_compile_features(loader_node PUBLIC cxx_std_23)
target_compile_options(loader_node PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(autoware_map_projection_loader src/autoware_map_projection_loader.cpp)
target_link_libraries(autoware_map_projection_loader PRIVATE loader_node)
target_compile_features(autoware_map_projection_loader PRIVATE cxx_std_23)

install(TARGETS autoware_map_projection_loader RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/autoware_map_projection_loader")

enable_testing()

# The upstream unit test of the core, as it is.
add_executable(test_load_info_from_yaml test/test_load_info_from_yaml.cpp)
target_link_libraries(test_load_info_from_yaml PRIVATE loader_core GTest::gmock GTest::gtest_main)
target_compile_features(test_load_info_from_yaml PRIVATE cxx_std_23)
hypha_add_test(test_load_info_from_yaml)

# The step through StepHarness, on the upstream test data.
add_executable(map_projection_loader_step_test test/test_map_projection_loader_step.cpp)
target_link_libraries(map_projection_loader_step_test PRIVATE loader_node GTest::gtest_main)
target_compile_features(map_projection_loader_step_test PRIVATE cxx_std_23)
target_compile_definitions(map_projection_loader_step_test PRIVATE
  LOADER_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_map_projection_loader.toml"
  LOADER_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/test/data"
  LOADER_TEST_DIR="${CMAKE_CURRENT_BINARY_DIR}")
hypha_add_test(map_projection_loader_step_test)

# A configuration the node refuses: exit 78, never restarted; the usage line: exit 2; a valid file: it starts and keeps running. The shipped
# file names a yaml relative to where the node runs: the tests run on a copy that names the upstream test data.
file(READ "${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_map_projection_loader.toml" LOADER_SHIPPED)
string(REPLACE "map_projector_info_path = \"map_projector_info.yaml\""
  "map_projector_info_path = \"${CMAKE_CURRENT_SOURCE_DIR}/test/data/map_projector_info_mgrs.yaml\"" LOADER_SHIPPED "${LOADER_SHIPPED}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/startup.toml" "${LOADER_SHIPPED}")
set(LOADER_CONFIG "${CMAKE_CURRENT_BINARY_DIR}/startup.toml")
foreach(case IN ITEMS missing badvalue notprojection text unread malformed nofile)
  hypha_add_test(autoware_map_projection_loader_startup_${case} COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:autoware_map_projection_loader> -DCASE=${case} -DEXPECTED=78
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR} -DCONFIG=${LOADER_CONFIG}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
endforeach()
hypha_add_test(autoware_map_projection_loader_startup_usage COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_map_projection_loader> -DCASE=usage -DEXPECTED=2
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR} -DCONFIG=${LOADER_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
hypha_add_test(autoware_map_projection_loader_startup_runs COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_map_projection_loader> -DCASE=runs "-DEXPECTED=Process terminated due to timeout"
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR} -DCONFIG=${LOADER_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
