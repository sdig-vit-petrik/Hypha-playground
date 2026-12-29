# image_proc: the rectify and resize nodes of image_proc (image_pipeline) as two hypha triggered cycles, over the
# pinhole camera model of image_geometry (vision_opencv), built against an installed Hypha SDK.
#
#   cmake -S ports/image_proc -B build/image_proc -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/image_proc && ctest --test-dir build/image_proc

cmake_minimum_required(VERSION 3.20)
project(image_proc VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")
find_package(OpenCV REQUIRED)  # 4.x of the builder image, or 5.x (calib3d is calib and 3d there): every module
find_package(GTest REQUIRED)

# The ROS 2 names of the upstream cores (sensor_msgs::msg::CameraInfo, <sensor_msgs/msg/camera_info.hpp>),
# generated as aliases of the SDK's sensor_msgs types.
include("${CMAKE_CURRENT_SOURCE_DIR}/../ros2_names/ros2_names.cmake")
ros2_names(image_proc_ros2_headers PACKAGES sensor_msgs std_msgs)

# The pinhole camera model of image_geometry, as it is (a build that also holds autoware_image_projection_based_fusion, which
# takes it from here, makes it once).
if(NOT TARGET image_geometry)
  add_library(image_geometry STATIC src/pinhole_camera_model.cpp)
  target_include_directories(image_geometry PUBLIC inc)
  if(OpenCV_VERSION VERSION_GREATER_EQUAL 5)
    target_include_directories(image_geometry PUBLIC opencv5_compat)
  endif()
  target_link_libraries(image_geometry PUBLIC image_proc_ros2_headers hypha::sdk ${OpenCV_LIBS})
  target_compile_features(image_geometry PUBLIC cxx_std_23)
endif()

# The rectification and the resizing: the bodies of the callbacks of the two upstream nodes.
add_library(image_proc_core STATIC src/rectify.cpp src/resize.cpp)
target_link_libraries(image_proc_core PUBLIC image_geometry)
target_compile_features(image_proc_core PUBLIC cxx_std_23)
target_compile_options(image_proc_core PRIVATE -Wall -Wextra -Wpedantic)

# The nodes: the cycles on the images, and the processes.
add_library(image_proc_nodes STATIC src/rectify_node.cpp src/resize_node.cpp)
target_link_libraries(image_proc_nodes PUBLIC image_proc_core hypha_companions hypha::sdk)
target_compile_features(image_proc_nodes PUBLIC cxx_std_23)
target_compile_options(image_proc_nodes PRIVATE -Wall -Wextra -Wpedantic)

foreach(node IN ITEMS rectify resize)
  hypha_add_node(image_proc_${node} src/image_proc_${node}.cpp)
  target_link_libraries(image_proc_${node} PRIVATE image_proc_nodes)
  target_compile_features(image_proc_${node} PRIVATE cxx_std_23)
  target_compile_options(image_proc_${node} PRIVATE -Wall -Wextra -Wpedantic)
  install(TARGETS image_proc_${node} RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
endforeach()
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/image_proc")

enable_testing()

# The upstream unit test of the pinhole camera model, unchanged.
add_executable(test_pinhole_camera_model test/test_pinhole_camera_model.cpp)
target_link_libraries(test_pinhole_camera_model PRIVATE image_geometry GTest::gtest_main)
hypha_add_test(test_pinhole_camera_model)

# The steps through StepHarness.
add_executable(image_proc_step_test test/test_image_proc_step.cpp)
target_link_libraries(image_proc_step_test PRIVATE image_proc_nodes GTest::gtest_main)
target_compile_features(image_proc_step_test PRIVATE cxx_std_23)
target_compile_options(image_proc_step_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(image_proc_step_test PRIVATE
  RECTIFY_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/image_proc_rectify_test.toml"
  RESIZE_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/image_proc_resize_test.toml")
hypha_add_test(image_proc_step_test)

# A configuration a node refuses: exit 78, never restarted; the usage line: exit 2; the shipped file: it runs.
foreach(node IN ITEMS rectify resize)
  set(config "${CMAKE_CURRENT_SOURCE_DIR}/config/image_proc_${node}.toml")
  foreach(case IN ITEMS missing range queue bound text unread malformed nofile)
    hypha_add_test(image_proc_${node}_startup_${case} COMMAND ${CMAKE_COMMAND}
      -DNODE=$<TARGET_FILE:image_proc_${node}> -DCASE=${case} -DEXPECTED=78
      -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR} -DCONFIG=${config}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
  endforeach()
  hypha_add_test(image_proc_${node}_startup_usage COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:image_proc_${node}> -DCASE=usage -DEXPECTED=2
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR} -DCONFIG=${config}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
  hypha_add_test(image_proc_${node}_startup_runs COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:image_proc_${node}> -DCASE=runs "-DEXPECTED=Process terminated due to timeout"
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR} -DCONFIG=${config}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
endforeach()
