# autoware_ground_filter: the ground filter of Autoware (autoware_ground_filter of autoware_core) as one hypha triggered
# cycle, built against an installed Hypha SDK. PCL (the system's: brew install pcl, libpcl-dev) is the point and index
# types of the core and of autoware_point_types.
#
#   cmake -S ports/autoware_ground_filter -B build/autoware_ground_filter -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/autoware_ground_filter && ctest --test-dir build/autoware_ground_filter

cmake_minimum_required(VERSION 3.20)
project(autoware_ground_filter VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(Boost REQUIRED)            # PCL's point types use boost::mpl
find_package(PCL REQUIRED COMPONENTS common)
find_package(GTest REQUIRED)

# The ROS 2 names of the upstream core (sensor_msgs::msg::PointCloud2, geometry_msgs::msg::Point), generated as aliases of
# the SDK's types.
include("${CMAKE_CURRENT_SOURCE_DIR}/../ros2_names/ros2_names.cmake")
ros2_names(ground_filter_ros2_headers PACKAGES sensor_msgs std_msgs geometry_msgs)

# The headers taken from other upstream packages, unchanged but for the one include of the wrapper (UPSTREAM.md).
add_library(ground_filter_third_party INTERFACE)
target_include_directories(ground_filter_third_party INTERFACE
  third_party/autoware_utils_math
  third_party/autoware_point_types
  third_party/point_cloud_msg_wrapper)

# The core: the grid, the filter and the layout check.
add_library(ground_filter_core STATIC src/ground_filter.cpp src/sanity_check.cpp)
target_include_directories(ground_filter_core PUBLIC src inc ${CMAKE_CURRENT_SOURCE_DIR}/../autoware_pcl_conversions/inc)
target_link_libraries(ground_filter_core PUBLIC ground_filter_ros2_headers ground_filter_third_party hypha::sdk Eigen3::Eigen Boost::headers ${PCL_LIBRARIES})
target_include_directories(ground_filter_core SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})
target_compile_definitions(ground_filter_core PUBLIC ${PCL_DEFINITIONS})
target_compile_features(ground_filter_core PUBLIC cxx_std_23)
target_compile_options(ground_filter_core PRIVATE -Wall -Wextra -Wpedantic)

# The node: the cycle on the input clouds, and the process.
add_library(ground_filter_node STATIC src/ground_filter_node.cpp)
target_link_libraries(ground_filter_node PUBLIC ground_filter_core hypha_companions hypha::sdk)
target_compile_features(ground_filter_node PUBLIC cxx_std_23)
target_compile_options(ground_filter_node PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(autoware_ground_filter src/autoware_ground_filter.cpp)
target_link_libraries(autoware_ground_filter PRIVATE ground_filter_node)
target_compile_features(autoware_ground_filter PRIVATE cxx_std_23)
target_compile_options(autoware_ground_filter PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS autoware_ground_filter RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/autoware_ground_filter")

enable_testing()

# The upstream unit tests of the core.
foreach(test IN ITEMS test_ground_filter test_sanity_check)
  add_executable(${test} test/${test}.cpp)
  target_link_libraries(${test} PRIVATE ground_filter_core GTest::gtest_main)
  target_compile_features(${test} PRIVATE cxx_std_23)
  hypha_add_test(${test})
endforeach()

# The step through StepHarness, with the shipped parameter file.
add_executable(ground_filter_step_test test/test_ground_filter_step.cpp)
target_link_libraries(ground_filter_step_test PRIVATE ground_filter_node GTest::gtest_main)
target_compile_features(ground_filter_step_test PRIVATE cxx_std_23)
target_compile_options(ground_filter_step_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(ground_filter_step_test PRIVATE
  GROUND_FILTER_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_ground_filter.toml")
hypha_add_test(ground_filter_step_test)

# A configuration the node refuses: exit 78, never restarted; the usage line: exit 2.
set(GROUND_FILTER_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_ground_filter.toml")
foreach(case IN ITEMS missing badvalue queue bound text unread malformed nofile)
  hypha_add_test(autoware_ground_filter_startup_${case} COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:autoware_ground_filter>
    -DCASE=${case}
    -DEXPECTED=78
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
    -DCONFIG=${GROUND_FILTER_CONFIG}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
endforeach()
hypha_add_test(autoware_ground_filter_startup_usage COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_ground_filter>
  -DCASE=usage
  -DEXPECTED=2
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${GROUND_FILTER_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
hypha_add_test(autoware_ground_filter_startup_runs COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_ground_filter>
  -DCASE=runs
  "-DEXPECTED=Process terminated due to timeout"
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${GROUND_FILTER_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
