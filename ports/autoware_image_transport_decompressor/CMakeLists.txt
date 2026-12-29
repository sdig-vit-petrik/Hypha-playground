# autoware_image_transport_decompressor: the image_transport_decompressor of Autoware
# (autoware_image_transport_decompressor) as one hypha triggered cycle, built against an installed Hypha SDK.
#
#   cmake -S ports/autoware_image_transport_decompressor -B build/autoware_image_transport_decompressor -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/autoware_image_transport_decompressor && ctest --test-dir build/autoware_image_transport_decompressor

cmake_minimum_required(VERSION 3.20)
project(autoware_image_transport_decompressor VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")
find_package(OpenCV REQUIRED)  # 4.x of the builder image, or 5.x (calib3d is calib and 3d there): every module
find_package(GTest REQUIRED)

# The ROS 2 names of the upstream core (sensor_msgs::msg::Image, <sensor_msgs/msg/image.hpp>),
# generated as aliases of the SDK's sensor_msgs types.
include("${CMAKE_CURRENT_SOURCE_DIR}/../ros2_names/ros2_names.cmake")
ros2_names(decompressor_ros2_headers PACKAGES sensor_msgs std_msgs)

# The core: decompress() of upstream, and the decode() it is made of.
add_library(image_transport_decompressor STATIC src/image_transport_decompressor.cpp)
target_include_directories(image_transport_decompressor PUBLIC inc)
target_link_libraries(image_transport_decompressor PUBLIC
  decompressor_ros2_headers hypha::sdk ${OpenCV_LIBS})
target_compile_features(image_transport_decompressor PUBLIC cxx_std_23)
target_compile_options(image_transport_decompressor PRIVATE -Wall -Wextra -Wpedantic)

# The node: the cycle on the compressed images, and the process.
add_library(image_transport_decompressor_node STATIC src/image_transport_decompressor_node.cpp)
target_link_libraries(image_transport_decompressor_node PUBLIC image_transport_decompressor hypha_companions hypha::sdk)
target_compile_features(image_transport_decompressor_node PUBLIC cxx_std_23)
target_compile_options(image_transport_decompressor_node PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(autoware_image_transport_decompressor src/autoware_image_transport_decompressor.cpp)
target_link_libraries(autoware_image_transport_decompressor PRIVATE image_transport_decompressor_node)
target_compile_features(autoware_image_transport_decompressor PRIVATE cxx_std_23)
target_compile_options(autoware_image_transport_decompressor PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS autoware_image_transport_decompressor RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/autoware_image_transport_decompressor")

enable_testing()

# The upstream unit test of decompress(), with the edits of UPSTREAM.md.
add_executable(test_image_transport_decompressor test/test_image_transport_decompressor.cpp)
target_link_libraries(test_image_transport_decompressor PRIVATE image_transport_decompressor GTest::gtest_main)
target_compile_features(test_image_transport_decompressor PRIVATE cxx_std_23)
hypha_add_test(test_image_transport_decompressor)

# The step through StepHarness.
add_executable(decompressor_step_test test/test_decompressor_step.cpp)
target_link_libraries(decompressor_step_test PRIVATE image_transport_decompressor_node GTest::gtest_main)
target_compile_features(decompressor_step_test PRIVATE cxx_std_23)
target_compile_options(decompressor_step_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(decompressor_step_test PRIVATE
  DECOMPRESSOR_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/autoware_image_transport_decompressor_test.toml")
hypha_add_test(decompressor_step_test)

# A configuration the node refuses: exit 78, never restarted; the usage line: exit 2.
set(DECOMPRESSOR_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_image_transport_decompressor.toml")
foreach(case IN ITEMS missing queue bound text unread malformed nofile)
  hypha_add_test(autoware_image_transport_decompressor_startup_${case} COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:autoware_image_transport_decompressor>
    -DCASE=${case}
    -DEXPECTED=78
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
    -DCONFIG=${DECOMPRESSOR_CONFIG}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
endforeach()
hypha_add_test(autoware_image_transport_decompressor_startup_usage COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_image_transport_decompressor>
  -DCASE=usage
  -DEXPECTED=2
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${DECOMPRESSOR_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
hypha_add_test(autoware_image_transport_decompressor_startup_runs COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_image_transport_decompressor>
  -DCASE=runs
  "-DEXPECTED=Process terminated due to timeout"
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${DECOMPRESSOR_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
