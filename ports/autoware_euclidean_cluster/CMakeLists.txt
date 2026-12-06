# autoware_euclidean_cluster: the euclidean clustering of Autoware (autoware_euclidean_cluster of autoware_universe: the
# euclidean_cluster and the voxel_grid_based_euclidean_cluster) as two hypha triggered cycles, built against an installed
# Hypha SDK. PCL (the system's: brew install pcl, libpcl-dev) is the cloud, the voxel grid and the kd-tree of the core.
#
#   cmake -S ports/autoware_euclidean_cluster -B build/autoware_euclidean_cluster -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/autoware_euclidean_cluster && ctest --test-dir build/autoware_euclidean_cluster

cmake_minimum_required(VERSION 3.20)
project(autoware_euclidean_cluster VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(Boost REQUIRED)            # PCL's point types use boost::mpl
find_package(PCL REQUIRED COMPONENTS common kdtree search segmentation filters)
find_package(GTest REQUIRED)

# The messages of the stack that the clusters are sent in, from autoware_msgs and tier4_autoware_msgs (the files as they are), in
# directories that the ports share (ports/autoware_perception_msgs/, ports/tier4_perception_msgs/): one build may hold them all
# (systems/autoware).
hypha_generate_messages(
  PACKAGE unique_identifier_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../unique_identifier_msgs/msg")
hypha_generate_messages(
  PACKAGE autoware_perception_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../autoware_perception_msgs/msg"
  DEPENDS std_msgs geometry_msgs unique_identifier_msgs)
hypha_generate_messages(
  PACKAGE tier4_perception_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../tier4_perception_msgs/msg"
  DEPENDS std_msgs sensor_msgs autoware_perception_msgs)

# The ROS 2 names of the upstream core (sensor_msgs::msg::PointCloud2, tier4_perception_msgs::msg::DetectedObjectsWithFeature,
# ...), generated as aliases of the SDK's and these types.
# The package is shared by several ports (ports/autoware_internal_debug_msgs/): one build may hold them all (systems/autoware).
hypha_generate_messages(
  PACKAGE autoware_internal_debug_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../autoware_internal_debug_msgs/msg")
include("${CMAKE_CURRENT_SOURCE_DIR}/../ros2_names/ros2_names.cmake")
ros2_names(cluster_ros2_headers PACKAGES
  std_msgs geometry_msgs sensor_msgs autoware_perception_msgs tier4_perception_msgs autoware_internal_debug_msgs)

# The core: the two clusterings and the conversions of their clusters to the message.
add_library(cluster_core STATIC
  src/euclidean_cluster.cpp
  src/voxel_grid_based_euclidean_cluster.cpp
  src/utils.cpp)
target_include_directories(cluster_core PUBLIC src inc ${CMAKE_CURRENT_SOURCE_DIR}/../rclcpp_stand_in/inc ${CMAKE_CURRENT_SOURCE_DIR}/../autoware_pcl_conversions/inc third_party/autoware_utils_system)
target_include_directories(cluster_core SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})
target_compile_definitions(cluster_core PUBLIC ${PCL_DEFINITIONS})
target_link_libraries(cluster_core PUBLIC hypha_companions cluster_ros2_headers hypha::sdk Eigen3::Eigen Boost::headers ${PCL_LIBRARIES})
target_compile_features(cluster_core PUBLIC cxx_std_23)
target_compile_options(cluster_core PRIVATE -Wall -Wextra -Wpedantic)

# The nodes: the cycles on the input clouds, and the two processes.
add_library(cluster_node STATIC src/cluster_node.cpp)
target_link_libraries(cluster_node PUBLIC cluster_core hypha::sdk)
target_compile_features(cluster_node PUBLIC cxx_std_23)
target_compile_options(cluster_node PRIVATE -Wall -Wextra -Wpedantic)

foreach(process IN ITEMS autoware_euclidean_cluster autoware_voxel_grid_based_euclidean_cluster)
  hypha_add_node(${process} src/${process}.cpp)
  target_link_libraries(${process} PRIVATE cluster_node)
  target_compile_features(${process} PRIVATE cxx_std_23)
  target_compile_options(${process} PRIVATE -Wall -Wextra -Wpedantic)
  install(TARGETS ${process} RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
endforeach()
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/autoware_euclidean_cluster")

enable_testing()

# The upstream unit tests of the voxel-grid clustering (they have their own main), with the point types of
# autoware_point_types.
add_executable(test_voxel_grid_based_euclidean_cluster test/test_voxel_grid_based_euclidean_cluster.cpp)
target_include_directories(test_voxel_grid_based_euclidean_cluster PRIVATE third_party/autoware_point_types third_party/point_cloud_msg_wrapper)
target_link_libraries(test_voxel_grid_based_euclidean_cluster PRIVATE cluster_core GTest::gtest)
target_compile_features(test_voxel_grid_based_euclidean_cluster PRIVATE cxx_std_23)
hypha_add_test(test_voxel_grid_based_euclidean_cluster)

# The step through StepHarness, with the shipped parameter files, for both nodes.
add_executable(cluster_step_test test/test_cluster_step.cpp)
target_link_libraries(cluster_step_test PRIVATE cluster_node GTest::gtest_main)
target_compile_features(cluster_step_test PRIVATE cxx_std_23)
target_compile_options(cluster_step_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(cluster_step_test PRIVATE
  EUCLIDEAN_CLUSTER_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_euclidean_cluster.toml"
  VOXEL_GRID_CLUSTER_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_voxel_grid_based_euclidean_cluster.toml")
hypha_add_test(cluster_step_test)

# A configuration a node refuses: exit 78, never restarted; the usage line: exit 2. Each of the two processes.
foreach(process IN ITEMS autoware_euclidean_cluster autoware_voxel_grid_based_euclidean_cluster)
  set(config "${CMAKE_CURRENT_SOURCE_DIR}/config/${process}.toml")
  foreach(case IN ITEMS missing badvalue queue text unread malformed nofile)
    hypha_add_test(${process}_startup_${case} COMMAND ${CMAKE_COMMAND}
      -DNODE=$<TARGET_FILE:${process}>
      -DCASE=${case}
      -DEXPECTED=78
      -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
      -DCONFIG=${config}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
  endforeach()
  hypha_add_test(${process}_startup_usage COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:${process}>
    -DCASE=usage
    -DEXPECTED=2
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
    -DCONFIG=${config}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
  hypha_add_test(${process}_startup_runs COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:${process}>
    -DCASE=runs
    "-DEXPECTED=Process terminated due to timeout"
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
    -DCONFIG=${config}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
endforeach()
