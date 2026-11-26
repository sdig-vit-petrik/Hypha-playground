# hesai_lidar: the Hesai lidar driver node (HesaiLidar_ROS_2.0, ROS 1 side) and its messages,
# built against an installed Hypha SDK. The vendor SDK (UPSTREAM.md) is built unchanged, as
# static libraries, from HESAI_SDK_DIR.
#
#   cmake -S ports/hesai_lidar -B build/hesai_lidar -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/hesai_lidar && ctest --test-dir build/hesai_lidar
#
# The vendor SDK does not build on macOS (UPSTREAM.md): scripts/in-container.sh hesai_lidar
# builds and tests it in the Hypha builder container.

cmake_minimum_required(VERSION 3.25)
project(hesai_lidar VERSION 2.0.12 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
find_package(GTest REQUIRED)
find_package(Threads REQUIRED)

# The vendor SDK, a git submodule of the upstream repository; its libraries are static.
set(HESAI_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../.upstream/hesai_lidar/src/driver/HesaiLidar_SDK_2.0"
  CACHE PATH "The vendor SDK: HesaiLidar_SDK_2.0")
set(DISENABLE_TEST_CC ON)
set(WITH_PTCS_USE ON)  # OpenSSL is in the builder image: the PTC client keeps its TLS mode
add_subdirectory("${HESAI_SDK_DIR}" sdk SYSTEM)

# The driver's own messages, copied unchanged from upstream msg/. The package keeps the
# ROS 1 name, so the headers stay at hesai_ros_driver/<Name>.h.
hypha_generate_messages(
  PACKAGE hesai_ros_driver
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/msg"
  DEPENDS std_msgs)

# Version.h, from the upstream Version.h.in and the version of its CMakeLists.txt.
set(VERSION_MAJOR 2)
set(VERSION_MINOR 0)
set(VERSION_TINY 12)
configure_file("${CMAKE_CURRENT_SOURCE_DIR}/Version.h.in" "${CMAKE_CURRENT_BINARY_DIR}/Version.h")

# The conversions of the SDK's data into messages and the parameter reader, for the node and
# its tests.
add_library(hesai_driver_lib STATIC src/to_ros_msg.cpp src/read_driver_param.cpp)
target_include_directories(hesai_driver_lib PUBLIC inc)
target_link_libraries(hesai_driver_lib PUBLIC hypha::sdk hesai_ros_driver hesai_sdk_lib)
target_compile_features(hesai_driver_lib PUBLIC cxx_std_23)

add_executable(hesai_ros_driver_node src/hesai_ros_driver_node.cpp)
target_include_directories(hesai_ros_driver_node PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
target_link_libraries(hesai_ros_driver_node PRIVATE hesai_driver_lib Threads::Threads)
target_compile_options(hesai_ros_driver_node PRIVATE -Wall -Wextra -Wpedantic)

# The SDK is a shared library, so an installed binary has to find it.
get_target_property(HYPHA_FFI_LIBRARY hypha::ffi IMPORTED_LOCATION)
get_filename_component(HYPHA_FFI_LIBRARY_DIR "${HYPHA_FFI_LIBRARY}" DIRECTORY)
set_target_properties(hesai_ros_driver_node PROPERTIES INSTALL_RPATH "${HYPHA_FFI_LIBRARY_DIR}")

install(TARGETS hesai_ros_driver_node RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/hesai_lidar")
install(DIRECTORY launch/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/hesai_lidar")

enable_testing()

add_executable(hesai_messages_test test/test_messages.cpp)
target_link_libraries(hesai_messages_test PRIVATE hesai_ros_driver hypha::sdk GTest::gtest_main)
target_compile_features(hesai_messages_test PRIVATE cxx_std_23)
target_compile_options(hesai_messages_test PRIVATE -Wall -Wextra -Wpedantic)
hypha_add_test(hesai_messages_test)

add_executable(hesai_handover_test test/test_handover.cpp)
target_include_directories(hesai_handover_test PRIVATE inc)
target_link_libraries(hesai_handover_test PRIVATE Threads::Threads GTest::gtest_main)
target_compile_features(hesai_handover_test PRIVATE cxx_std_23)
target_compile_options(hesai_handover_test PRIVATE -Wall -Wextra -Wpedantic)
hypha_add_test(hesai_handover_test)

add_executable(hesai_conversion_test test/test_conversions.cpp)
target_link_libraries(hesai_conversion_test PRIVATE hesai_driver_lib GTest::gtest_main)
target_compile_options(hesai_conversion_test PRIVATE -Wall -Wextra -Wpedantic)
hypha_add_test(hesai_conversion_test)

# The synthetic capture of one PandarXT-32 (test/make_xt32_pcap.py): 6 frames, and the same with
# 3 sequence numbers skipped.
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(HESAI_TEST_PCAP "${CMAKE_CURRENT_BINARY_DIR}/xt32.pcap")
set(HESAI_TEST_PCAP_WITH_LOSS "${CMAKE_CURRENT_BINARY_DIR}/xt32_with_loss.pcap")
add_custom_command(
  OUTPUT "${HESAI_TEST_PCAP}" "${HESAI_TEST_PCAP_WITH_LOSS}"
  COMMAND Python3::Interpreter "${CMAKE_CURRENT_SOURCE_DIR}/test/make_xt32_pcap.py" "${HESAI_TEST_PCAP}" 6
  COMMAND Python3::Interpreter "${CMAKE_CURRENT_SOURCE_DIR}/test/make_xt32_pcap.py" "${HESAI_TEST_PCAP_WITH_LOSS}" 6 3
  DEPENDS test/make_xt32_pcap.py)
add_custom_target(hesai_test_pcaps ALL DEPENDS "${HESAI_TEST_PCAP}" "${HESAI_TEST_PCAP_WITH_LOSS}")

# The node on a bus, on the capture (test/pcap_node.toml): one ctest entry for each case.
add_executable(hesai_driver_test test/test_driver.cpp)
add_dependencies(hesai_driver_test hesai_test_pcaps)
target_link_libraries(hesai_driver_test PRIVATE hesai_driver_lib GTest::gtest_main)
target_compile_options(hesai_driver_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(hesai_driver_test PRIVATE
  HESAI_DRIVER_NODE="$<TARGET_FILE:hesai_ros_driver_node>"
  HESAI_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test"
  HESAI_TEST_PCAP="${HESAI_TEST_PCAP}"
  HESAI_TEST_PCAP_WITH_LOSS="${HESAI_TEST_PCAP_WITH_LOSS}"
  HESAI_TEST_WORK_DIR="${CMAKE_CURRENT_BINARY_DIR}")

foreach(case IN ITEMS
    EveryCloudOfTheCaptureArrivesWithItsSizeAndStamp
    TheCloudHasTheSixFieldsOfTheUpstreamNode
    EveryPointOfAFullCloudIsWhatTheCaptureSays
    ACaptureWithoutGapsReportsNoPacketLoss
    SkippedSequenceNumbersAreReportedAsLostPackets
    TheRawPacketsAreSentWhenTheirTopicsAreSet
    ACloudAboveItsBoundIsRefusedAndTheNodeRunsOn
    EveryCloudOfAFastPlayIsReceivedOrCounted
    InterruptEndsTheNodeWhileItPlays
    ALiveSourceWaitingForItsLidarReportsItsStateAndEndsOnInterrupt)
  hypha_add_test(hesai_driver_${case} COMMAND hesai_driver_test --gtest_filter=DriverTest.${case})
  set_tests_properties(hesai_driver_${case} PROPERTIES TIMEOUT 120)
endforeach()

# A node refuses a configuration it cannot run: exit 78, never restarted. The cases of
# test/startup_exit_code.cmake change test/pcap_node.toml, whose paths the environment gives.
foreach(case IN ITEMS missing malformed unsupported badvalue unread)
  hypha_add_test(hesai_ros_driver_node_startup_${case} COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:hesai_ros_driver_node>
    -DCASE=${case}
    -DEXPECTED=78
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
    -DCONFIG=${CMAKE_CURRENT_SOURCE_DIR}/test/pcap_node.toml
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
  set_tests_properties(hesai_ros_driver_node_startup_${case} PROPERTIES
    ENVIRONMENT "HESAI_TEST_DIR=${CMAKE_CURRENT_SOURCE_DIR}/test;HESAI_TEST_PCAP=${HESAI_TEST_PCAP}")
endforeach()

# A pcap that cannot be opened is not a configuration the node can tell from a lidar that does not
# answer: the run fails (70), and a supervisor restarts it.
hypha_add_test(hesai_ros_driver_node_startup_nopcap COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:hesai_ros_driver_node>
  -DCASE=nopcap
  -DEXPECTED=70
  -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
  -DCONFIG=${CMAKE_CURRENT_SOURCE_DIR}/test/pcap_node.toml
  -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
set_tests_properties(hesai_ros_driver_node_startup_nopcap PROPERTIES
  ENVIRONMENT "HESAI_TEST_DIR=${CMAKE_CURRENT_SOURCE_DIR}/test;HESAI_TEST_PCAP=${HESAI_TEST_PCAP}")
