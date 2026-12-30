# autoware_yolox: the YOLOX detector of Autoware (autoware_tensorrt_yolox of autoware_universe) on the CPU, as one hypha triggered
# cycle, built against an installed Hypha SDK. The network is run by OpenCV's dnn module; the weights are the official COCO
# yolox_tiny.onnx, which scripts/fetch-vendor.sh puts in .upstream/autoware_yolox/ (the tests need them).
#
#   cmake -S ports/autoware_yolox -B build/autoware_yolox -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/autoware_yolox && ctest --test-dir build/autoware_yolox

cmake_minimum_required(VERSION 3.20)
project(autoware_yolox VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")
find_package(OpenCV REQUIRED)  # 4.x of the builder image, or 5.x: the dnn module
find_package(GTest REQUIRED)

# The messages of the stack that the detections are sent in (the files as they are, in directories that the ports share).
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

# The generated messages and their ROS 2 names (the headers of the messages come with this target).
include("${CMAKE_CURRENT_SOURCE_DIR}/../ros2_names/ros2_names.cmake")
ros2_names(yolox_ros2_headers PACKAGES std_msgs geometry_msgs sensor_msgs autoware_perception_msgs tier4_perception_msgs)

# The decoding of the output of the network, and the labels: upstream's.
add_library(yolox_core STATIC src/yolox_decoder.cpp src/label.cpp src/yolox_detector.cpp)
target_include_directories(yolox_core PUBLIC inc)
target_link_libraries(yolox_core PUBLIC yolox_ros2_headers hypha::sdk ${OpenCV_LIBS})
target_compile_features(yolox_core PUBLIC cxx_std_23)
target_compile_options(yolox_core PRIVATE -Wall -Wextra -Wpedantic)

# The node: the cycle on the images, and the process.
add_library(yolox_node STATIC src/yolox_node.cpp)
target_link_libraries(yolox_node PUBLIC yolox_core hypha_companions hypha::sdk)
target_compile_features(yolox_node PUBLIC cxx_std_23)
target_compile_options(yolox_node PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(autoware_yolox src/autoware_yolox.cpp)
target_link_libraries(autoware_yolox PRIVATE yolox_node)
target_compile_features(autoware_yolox PRIVATE cxx_std_23)
target_compile_options(autoware_yolox PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS autoware_yolox RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/autoware_yolox")

enable_testing()

# The weights, from scripts/fetch-vendor.sh; the shipped parameter file with its paths made absolute, for the tests.
set(YOLOX_MODEL "${CMAKE_CURRENT_SOURCE_DIR}/../../.upstream/autoware_yolox/yolox_tiny.onnx")
file(READ "${CMAKE_CURRENT_SOURCE_DIR}/config/autoware_yolox.toml" shipped)
string(REPLACE "\".upstream/autoware_yolox/yolox_tiny.onnx\"" "\"${YOLOX_MODEL}\"" shipped "${shipped}")
string(REPLACE "\"ports/autoware_yolox/config/" "\"${CMAKE_CURRENT_SOURCE_DIR}/config/" shipped "${shipped}")
set(YOLOX_TEST_CONFIG "${CMAKE_CURRENT_BINARY_DIR}/autoware_yolox_test.toml")
file(WRITE "${YOLOX_TEST_CONFIG}" "${shipped}")

# The upstream unit test of the labels, unchanged.
add_executable(test_label test/test_label.cpp)
target_link_libraries(test_label PRIVATE yolox_core GTest::gtest_main)
hypha_add_test(test_label)

# The decoder on a raw output made by hand; the detector and the node on a real image with the real weights.
foreach(name IN ITEMS decoder detector node)
  add_executable(yolox_${name}_test test/test_yolox_${name}.cpp)
  target_link_libraries(yolox_${name}_test PRIVATE yolox_node GTest::gtest_main)
  target_compile_features(yolox_${name}_test PRIVATE cxx_std_23)
  target_compile_options(yolox_${name}_test PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(yolox_${name}_test PRIVATE
    YOLOX_TEST_CONFIG="${YOLOX_TEST_CONFIG}"
    YOLOX_TEST_IMAGE="${CMAKE_CURRENT_SOURCE_DIR}/test/test_image.jpg"
    YOLOX_MODEL="${YOLOX_MODEL}"
    YOLOX_LABELS="${CMAKE_CURRENT_SOURCE_DIR}/config/coco_label.txt"
    YOLOX_REMAP="${CMAKE_CURRENT_SOURCE_DIR}/config/roi_label_remap.csv")
  hypha_add_test(yolox_${name}_test)
endforeach()
set_tests_properties(yolox_detector_test yolox_node_test PROPERTIES TIMEOUT 180)

# A configuration the node refuses: exit 78, never restarted; the usage line: exit 2; the shipped file: it runs.
foreach(case IN ITEMS missing range queue bound text unread nomodel nolabel malformed nofile)
  hypha_add_test(autoware_yolox_startup_${case} COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:autoware_yolox> -DCASE=${case} -DEXPECTED=78
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR} -DCONFIG=${YOLOX_TEST_CONFIG}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
endforeach()
hypha_add_test(autoware_yolox_startup_usage COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_yolox> -DCASE=usage -DEXPECTED=2
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR} -DCONFIG=${YOLOX_TEST_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
hypha_add_test(autoware_yolox_startup_runs COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:autoware_yolox> -DCASE=runs "-DEXPECTED=Process terminated due to timeout"
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR} -DCONFIG=${YOLOX_TEST_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
