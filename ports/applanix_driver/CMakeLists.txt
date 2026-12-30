# applanix_driver: the Applanix POS LV driver of Autoware (autowarefoundation/applanix, applanix_driver): its GSOF types and parsers and its
# conversions into the messages of ROS and Autoware, and a hypha cycle that converts the recorded GSOF INS solution of a bag (the Leo Drive
# Isuzu bags record it) as the driver converts the live one. Built against an installed Hypha SDK; GeographicLib is the system's.
#
#   cmake -S ports/applanix_driver -B build/applanix_driver -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/applanix_driver && ctest --test-dir build/applanix_driver

cmake_minimum_required(VERSION 3.20)
project(applanix_driver VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")
find_package(GTest REQUIRED)
find_path(GeographicLib_INCLUDE_DIR GeographicLib/Config.h PATH_SUFFIXES GeographicLib)
find_library(GeographicLib_LIBRARIES NAMES GeographicLib Geographic)
if(NOT GeographicLib_INCLUDE_DIR OR NOT GeographicLib_LIBRARIES)
  message(FATAL_ERROR "applanix_driver needs GeographicLib: brew install geographiclib, libgeographiclib-dev")
endif()

# The driver's messages and services (applanix_msgs, as they are), and the Autoware orientation from the directory the ports share.
hypha_generate_messages(
  PACKAGE applanix_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/msg/applanix_msgs"
  SRV_DIR "${CMAKE_CURRENT_SOURCE_DIR}/srv/applanix_msgs"
  DEPENDS std_msgs)
hypha_generate_messages(
  PACKAGE autoware_sensing_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../autoware_sensing_msgs/msg"
  DEPENDS std_msgs geometry_msgs)
include("${CMAKE_CURRENT_SOURCE_DIR}/../ros2_names/ros2_names.cmake")
ros2_names(applanix_ros2_headers PACKAGES
  std_msgs geometry_msgs sensor_msgs nav_msgs std_srvs applanix_msgs autoware_sensing_msgs)

# The core: the GSOF types, the parsers of the stream, the status, and the conversions.
add_library(applanix_core STATIC
  src/applanix_driver/gsof/message.cpp
  src/applanix_driver/gsof/message_parser.cpp
  src/applanix_driver/gsof/packet_parser.cpp
  src/applanix_driver/gsof/stream_parser.cpp
  src/util/status.cpp
  src/applanix_driver_ros/conversions.cpp
  src/gsof_from_ros.cpp)
target_include_directories(applanix_core PUBLIC include inc src third_party ${CMAKE_CURRENT_SOURCE_DIR}/../rclcpp_stand_in/inc ${CMAKE_CURRENT_SOURCE_DIR}/../request_reply/inc)
target_include_directories(applanix_core SYSTEM PUBLIC ${GeographicLib_INCLUDE_DIR})
target_link_libraries(applanix_core PUBLIC applanix_ros2_headers hypha::sdk ${GeographicLib_LIBRARIES})
target_compile_features(applanix_core PUBLIC cxx_std_23)

# The node: the cycle on the recorded GSOF records, and the process.
add_library(applanix_replay_node STATIC src/lvx_client_replay_node.cpp)
target_link_libraries(applanix_replay_node PUBLIC applanix_core hypha_companions hypha::sdk)
target_compile_features(applanix_replay_node PUBLIC cxx_std_23)
target_compile_options(applanix_replay_node PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(applanix_lvx_client_replay src/applanix_lvx_client_replay.cpp)
target_link_libraries(applanix_lvx_client_replay PRIVATE applanix_replay_node)
target_compile_features(applanix_lvx_client_replay PRIVATE cxx_std_23)

install(TARGETS applanix_lvx_client_replay RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/applanix_driver")

enable_testing()

# The upstream unit tests of the GSOF parsing, as they are. test_gsof reads captured packets (test/data/*.pcapng) with upstream's pcap reader:
# libpcap and Boost.Asio's buffer, built only where libpcap is (macOS has it; Debian: libpcap-dev).
add_executable(test_byteswap test/test_byteswap.cpp)
target_link_libraries(test_byteswap PRIVATE applanix_core GTest::gtest_main)
target_compile_features(test_byteswap PRIVATE cxx_std_23)
hypha_add_test(test_byteswap)

find_library(PCAP_LIBRARY NAMES pcap)
find_path(PCAP_INCLUDE_DIR pcap/pcap.h)
find_package(Boost)
if(PCAP_LIBRARY AND PCAP_INCLUDE_DIR AND Boost_FOUND)
  add_executable(test_gsof test/test_gsof.cpp src/network/pcap_reader.cpp)
  target_include_directories(test_gsof SYSTEM PRIVATE ${PCAP_INCLUDE_DIR})
  target_link_libraries(test_gsof PRIVATE applanix_core GTest::gtest_main ${PCAP_LIBRARY} Boost::headers)
  target_compile_features(test_gsof PRIVATE cxx_std_23)
  hypha_add_test(test_gsof)
  # upstream's test opens the captures by their names, in the directory it runs in
  set_tests_properties(test_gsof PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/test/data")
else()
  message(STATUS "applanix_driver: no libpcap, test_gsof is not built")
endif()

# The step through StepHarness, with the shipped parameter file.
add_executable(lvx_client_replay_step_test test/test_lvx_client_replay_step.cpp)
target_link_libraries(lvx_client_replay_step_test PRIVATE applanix_replay_node GTest::gtest_main)
target_compile_features(lvx_client_replay_step_test PRIVATE cxx_std_23)
target_compile_definitions(lvx_client_replay_step_test PRIVATE
  LVX_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/applanix_lvx_client_replay.toml")
hypha_add_test(lvx_client_replay_step_test)

# A configuration the node refuses: exit 78, never restarted; the usage line: exit 2; the shipped file: it starts and keeps running.
set(LVX_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/config/applanix_lvx_client_replay.toml")
foreach(case IN ITEMS text unread malformed nofile)
  hypha_add_test(applanix_lvx_client_replay_startup_${case} COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:applanix_lvx_client_replay> -DCASE=${case} -DEXPECTED=78
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR} -DCONFIG=${LVX_CONFIG}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
endforeach()
hypha_add_test(applanix_lvx_client_replay_startup_usage COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:applanix_lvx_client_replay> -DCASE=usage -DEXPECTED=2
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR} -DCONFIG=${LVX_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
hypha_add_test(applanix_lvx_client_replay_startup_runs COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:applanix_lvx_client_replay> -DCASE=runs "-DEXPECTED=Process terminated due to timeout"
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR} -DCONFIG=${LVX_CONFIG}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
