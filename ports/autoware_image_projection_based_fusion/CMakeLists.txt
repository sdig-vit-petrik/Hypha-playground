# autoware_image_projection_based_fusion: roi_cluster_fusion of Autoware (autoware_image_projection_based_fusion of
# autoware_universe) as one hypha cycle, built against an installed Hypha SDK. The pinhole camera model is image_geometry's, which
# ports/image_proc carries.
#
#   cmake -S ports/autoware_image_projection_based_fusion -B build/autoware_image_projection_based_fusion -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/autoware_image_projection_based_fusion && ctest --test-dir build/autoware_image_projection_based_fusion

cmake_minimum_required(VERSION 3.20)
project(autoware_image_projection_based_fusion VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(OpenCV REQUIRED)  # 4.x of the builder image, or 5.x
find_package(GTest REQUIRED)

# The messages of the stack that the clusters and the ROIs are sent in (the files as they are, in directories that the ports share).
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
include("${CMAKE_CURRENT_SOURCE_DIR}/../ros2_names/ros2_names.cmake")
ros2_names(fusion_ros2_headers PACKAGES std_msgs geometry_msgs sensor_msgs autoware_perception_msgs tier4_perception_msgs)

# The pinhole camera model of image_geometry: the one of ports/image_proc, which a build of both has made once.
if(NOT TARGET image_geometry)
  add_library(image_geometry STATIC ../image_proc/src/pinhole_camera_model.cpp)
  target_include_directories(image_geometry PUBLIC ../image_proc/inc)
  if(OpenCV_VERSION VERSION_GREATER_EQUAL 5)
    target_include_directories(image_geometry PUBLIC ../image_proc/opencv5_compat)
  endif()
  target_link_libraries(image_geometry PUBLIC fusion_ros2_headers hypha::sdk ${OpenCV_LIBS})
  target_compile_features(image_geometry PUBLIC cxx_std_23)
endif()

# The core: the projection, the geometry of the ROIs, and the fusion.
add_library(fusion_core STATIC
  src/camera_projection.cpp
  src/utils/geometry.cpp
  src/utils/utils.cpp
  src/roi_cluster_fusion.cpp)
target_include_directories(fusion_core PUBLIC inc ${CMAKE_CURRENT_SOURCE_DIR}/../rclcpp_stand_in/inc)
target_link_libraries(fusion_core PUBLIC hypha_companions fusion_ros2_headers image_geometry hypha::sdk Eigen3::Eigen ${OpenCV_LIBS})
target_compile_features(fusion_core PUBLIC cxx_std_23)
target_compile_options(fusion_core PRIVATE -Wall -Wextra -Wpedantic)

# The node: the cycle on the clusters and the ROIs, and the process.
add_library(fusion_node STATIC src/roi_cluster_fusion_node.cpp)
target_link_libraries(fusion_node PUBLIC fusion_core hypha::sdk)
target_compile_features(fusion_node PUBLIC cxx_std_23)
target_compile_options(fusion_node PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(autoware_roi_cluster_fusion src/autoware_roi_cluster_fusion.cpp)
target_link_libraries(autoware_roi_cluster_fusion PRIVATE fusion_node)
target_compile_features(autoware_roi_cluster_fusion PRIVATE cxx_std_23)
target_compile_options(autoware_roi_cluster_fusion PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS autoware_roi_cluster_fusion RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/autoware_image_projection_based_fusion")

enable_testing()

# The upstream unit tests of the geometry of the ROIs (they have their own main).
foreach(name IN ITEMS test_geometry test_calc_iou_functions)
  add_executable(${name} test/${name}.cpp)
  target_link_libraries(${name} PRIVATE fusion_core GTest::gtest)
  target_compile_features(${name} PRIVATE cxx_std_23)
  hypha_add_test(${name})
endforeach()

# The fusion on a camera made by hand, and the node on the harness.
foreach(name IN ITEMS fusion node)
  add_executable(roi_cluster_${name}_test test/test_roi_cluster_${name}.cpp)
  target_link_libraries(roi_cluster_${name}_test PRIVATE fusion_node GTest::gtest_main)
  target_compile_features(roi_cluster_${name}_test PRIVATE cxx_std_23)
  target_compile_options(roi_cluster_${name}_test PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(roi_cluster_${name}_test PRIVATE
    FUSION_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/autoware_roi_cluster_fusion_test.toml")
  hypha_add_test(roi_cluster_${name}_test)
endforeach()

# A configuration the node refuses: exit 78, never restarted; the usage line: exit 2; the shipped file: it runs.
set(FUSION_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_roi_cluster_fusion.toml")
foreach(case IN ITEMS missing range queue bound text unread cameras malformed nofile)
  hypha_add_test(autoware_roi_cluster_fusion_startup_${case} COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:autoware_roi_cluster_fusion> -DCASE=${case} -DEXPECTED=78
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR} -DCONFIG=${FUSION_CONFIG}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
endforeach()
hypha_add_test(autoware_roi_cluster_fusion_startup_usage COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_roi_cluster_fusion> -DCASE=usage -DEXPECTED=2
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR} -DCONFIG=${FUSION_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
hypha_add_test(autoware_roi_cluster_fusion_startup_runs COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_roi_cluster_fusion> -DCASE=runs "-DEXPECTED=Process terminated due to timeout"
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR} -DCONFIG=${FUSION_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
