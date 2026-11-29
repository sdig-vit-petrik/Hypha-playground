# autoware_gnss_poser: the GNSS poser of Autoware (autoware_gnss_poser of autoware_core) as one hypha cycle, built
# against an installed Hypha SDK.
#
#   cmake -S ports/autoware_gnss_poser -B build/autoware_gnss_poser -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/autoware_gnss_poser && ctest --test-dir build/autoware_gnss_poser

cmake_minimum_required(VERSION 3.20)
project(autoware_gnss_poser VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(Boost REQUIRED)
find_package(GTest REQUIRED)

# GeographicLib, as autoware_geography_utils finds it (its CMakeLists.txt): header and library, no config file. The
# library is libGeographic of GeographicLib 1 and libGeographicLib of 2 (Homebrew, Debian trixie and later).
find_path(GeographicLib_INCLUDE_DIR GeographicLib/Config.h PATH_SUFFIXES GeographicLib)
find_library(GeographicLib_LIBRARIES NAMES GeographicLib Geographic)
if(NOT GeographicLib_INCLUDE_DIR OR NOT GeographicLib_LIBRARIES)
  message(FATAL_ERROR "autoware_gnss_poser needs GeographicLib: brew install geographiclib, libgeographiclib-dev")
endif()

# The messages of the stack that the node and the core use, from autoware_msgs, autoware_internal_msgs and
# geographic_info (the messages are the files of those, unchanged; msg/ holds the ones this port uses).
# In directories that the ports share (ports/geographic_msgs/, ports/autoware_map_msgs/, ports/autoware_sensing_msgs/): one build may
# hold them all (systems/autoware).
if(NOT TARGET geographic_msgs)
  hypha_generate_messages(PACKAGE geographic_msgs MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../geographic_msgs/msg")
endif()
if(NOT TARGET autoware_map_msgs)
  hypha_generate_messages(
    PACKAGE autoware_map_msgs
    MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../autoware_map_msgs/msg"
    DEPENDS geographic_msgs)
endif()
if(NOT TARGET autoware_sensing_msgs)
  hypha_generate_messages(
    PACKAGE autoware_sensing_msgs
    MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../autoware_sensing_msgs/msg"
    DEPENDS std_msgs geometry_msgs)
endif()
# The package is shared by several ports (ports/autoware_internal_debug_msgs/): one build may hold them all (systems/autoware).
if(NOT TARGET autoware_internal_debug_msgs)
  hypha_generate_messages(
    PACKAGE autoware_internal_debug_msgs
    MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../autoware_internal_debug_msgs/msg")
endif()

# The ROS 2 names of the upstream core (sensor_msgs::msg::NavSatFix, geometry_msgs::msg::Point, ...), generated as
# aliases of the types above and the SDK's.
hypha_generate_ros2_headers(gnss_poser_ros2_headers PACKAGES
  sensor_msgs std_msgs geometry_msgs geographic_msgs autoware_map_msgs autoware_sensing_msgs autoware_internal_debug_msgs)

# The map projections: the part of Lanelet2 (lanelet2_core, lanelet2_io, lanelet2_projection) and of
# autoware_lanelet2_extension that autoware_geography_utils builds the projector from. third_party/ has the files of
# the two repositories as they are (UPSTREAM.md).
add_library(gnss_poser_lanelet2 STATIC
  third_party/lanelet2/lanelet2_projection/src/UTM.cpp
  third_party/lanelet2/lanelet2_projection/src/LocalCartesian.cpp
  third_party/autoware_lanelet2_extension/src/mgrs_projector.cpp
  third_party/autoware_lanelet2_extension/src/transverse_mercator_projector.cpp)
target_include_directories(gnss_poser_lanelet2 SYSTEM PUBLIC
  third_party/lanelet2/lanelet2_core/include
  third_party/lanelet2/lanelet2_io/include
  third_party/lanelet2/lanelet2_projection/include
  third_party/autoware_lanelet2_extension/include
  ${GeographicLib_INCLUDE_DIR})
target_link_libraries(gnss_poser_lanelet2 PUBLIC ${GeographicLib_LIBRARIES} Eigen3::Eigen Boost::headers)
target_compile_features(gnss_poser_lanelet2 PUBLIC cxx_std_23)
set_target_properties(gnss_poser_lanelet2 PROPERTIES POSITION_INDEPENDENT_CODE ON)

# autoware_geography_utils of autoware_core: the projection of a GNSS fix into the map frame and the conversion of
# its height.
add_library(gnss_poser_geography_utils STATIC
  geography_utils/src/height.cpp
  geography_utils/src/projection.cpp
  geography_utils/src/lanelet2_projector.cpp)
target_include_directories(gnss_poser_geography_utils PUBLIC geography_utils/include)
target_link_libraries(gnss_poser_geography_utils PUBLIC gnss_poser_lanelet2 gnss_poser_ros2_headers hypha::sdk)
target_compile_features(gnss_poser_geography_utils PUBLIC cxx_std_23)
target_compile_options(gnss_poser_geography_utils PRIVATE -Wall -Wextra -Wpedantic)

enable_testing()

# The upstream unit tests of autoware_geography_utils (one executable, as upstream builds them).
add_executable(test_geography_utils
  geography_utils/test/test_geography_utils.cpp
  geography_utils/test/test_height.cpp
  geography_utils/test/test_lanelet2_projector.cpp
  geography_utils/test/test_projection.cpp)
target_link_libraries(test_geography_utils PRIVATE gnss_poser_geography_utils GTest::gtest)
target_compile_features(test_geography_utils PRIVATE cxx_std_23)
hypha_add_test(test_geography_utils)

# The core: the poser of upstream's node, without rclcpp. The ROS 2 names come from the generated aliases; Eigen stands
# in for tf2's transforms.
add_library(gnss_poser_core STATIC src/gnss_poser.cpp)
target_include_directories(gnss_poser_core PUBLIC src)
target_link_libraries(gnss_poser_core PUBLIC gnss_poser_geography_utils gnss_poser_ros2_headers Eigen3::Eigen Boost::headers hypha::sdk)
target_compile_features(gnss_poser_core PUBLIC cxx_std_23)
target_compile_options(gnss_poser_core PRIVATE -Wall -Wextra -Wpedantic)

# The node: the cycle, and the process.
add_library(gnss_poser_node STATIC src/gnss_poser_node.cpp)
target_include_directories(gnss_poser_node PUBLIC inc)
target_link_libraries(gnss_poser_node PUBLIC gnss_poser_core hypha::sdk)
target_compile_features(gnss_poser_node PUBLIC cxx_std_23)
target_compile_options(gnss_poser_node PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(autoware_gnss_poser src/autoware_gnss_poser.cpp)
target_link_libraries(autoware_gnss_poser PRIVATE gnss_poser_node)
target_compile_features(autoware_gnss_poser PRIVATE cxx_std_23)
target_compile_options(autoware_gnss_poser PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS autoware_gnss_poser RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/autoware_gnss_poser")

enable_testing()

# The upstream unit tests of the helpers of the poser, against the core.
add_executable(test_gnss_poser test/test_gnss_poser.cpp)
target_link_libraries(test_gnss_poser PRIVATE gnss_poser_core GTest::gtest_main)
target_compile_features(test_gnss_poser PRIVATE cxx_std_23)
hypha_add_test(test_gnss_poser)

# The step through StepHarness, with the shipped parameter file.
add_executable(gnss_poser_step_test test/test_gnss_poser_step.cpp)
target_link_libraries(gnss_poser_step_test PRIVATE gnss_poser_node GTest::gtest_main)
target_compile_features(gnss_poser_step_test PRIVATE cxx_std_23)
target_compile_options(gnss_poser_step_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(gnss_poser_step_test PRIVATE
  GNSS_POSER_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_gnss_poser.toml"
  GNSS_POSER_TEST_DIR="${CMAKE_CURRENT_BINARY_DIR}")
hypha_add_test(gnss_poser_step_test)

# A configuration the node refuses: exit 78, never restarted; the usage line: exit 2.
set(GNSS_POSER_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_gnss_poser.toml")
foreach(case IN ITEMS missing badvalue badbuffer text unread malformed nofile)
  hypha_add_test(autoware_gnss_poser_startup_${case} COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:autoware_gnss_poser>
    -DCASE=${case}
    -DEXPECTED=78
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
    -DCONFIG=${GNSS_POSER_CONFIG}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
endforeach()
hypha_add_test(autoware_gnss_poser_startup_usage COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_gnss_poser>
  -DCASE=usage
  -DEXPECTED=2
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${GNSS_POSER_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
hypha_add_test(autoware_gnss_poser_startup_runs COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_gnss_poser>
  -DCASE=runs
  "-DEXPECTED=Process terminated due to timeout"
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${GNSS_POSER_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
