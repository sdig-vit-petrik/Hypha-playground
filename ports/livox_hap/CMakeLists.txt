# livox_hap: the Livox HAP lidar driver node (livox_ros_driver2, ROS 1 side) and its messages,
# built against an installed Hypha SDK. The vendor SDK, Livox-SDK2 (UPSTREAM.md), is built
# unchanged, as a static library, from LIVOX_SDK_DIR.
#
#   cmake -S ports/livox_hap -B build/livox_hap -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/livox_hap && ctest --test-dir build/livox_hap
#
# The tests run the node against a simulated HAP on UDP ports of the host, so they need the
# Linux network stack: scripts/in-container.sh livox_hap builds and tests it in the Hypha
# builder container.

cmake_minimum_required(VERSION 3.25)
project(livox_hap VERSION 1.2.8 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
find_package(GTest REQUIRED)
find_package(Threads REQUIRED)

# The vendor SDK; only the library of sdk_core is used, not its samples. Its CMakeLists asks for
# CMake 3.0, which CMake 4 refuses without this.
set(LIVOX_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../.upstream/livox_hap/Livox-SDK2"
  CACHE PATH "The vendor SDK: Livox-SDK2")
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)
add_subdirectory("${LIVOX_SDK_DIR}/sdk_core" sdk EXCLUDE_FROM_ALL SYSTEM)

# The driver's own messages, copied unchanged from upstream msg/. The package keeps the
# ROS 1 name, so the headers stay at livox_ros_driver2/<Name>.h.
hypha_generate_messages(
  PACKAGE livox_ros_driver2
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/msg"
  DEPENDS std_msgs)

# The conversions of the lidar's packets into frames and messages, the configuration and the
# bring-up of the lidar, for the node and its tests.
add_library(livox_hap_lib STATIC
  src/lidar_pub_handler.cpp src/to_ros_msg.cpp src/driver_config.cpp src/lidar_bring_up.cpp)
target_include_directories(livox_hap_lib PUBLIC inc)
target_link_libraries(livox_hap_lib PUBLIC hypha::sdk livox_ros_driver2 livox_lidar_sdk_static Threads::Threads)
target_compile_features(livox_hap_lib PUBLIC cxx_std_23)
target_compile_options(livox_hap_lib PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(livox_hap_lib PUBLIC LIVOX_HAP_VERSION="${PROJECT_VERSION}")

add_executable(livox_ros_driver2_node src/livox_hap_node.cpp)
target_link_libraries(livox_ros_driver2_node PRIVATE livox_hap_lib)
target_compile_options(livox_ros_driver2_node PRIVATE -Wall -Wextra -Wpedantic)

# The SDK is a shared library, so an installed binary has to find it.
get_target_property(HYPHA_FFI_LIBRARY hypha::ffi IMPORTED_LOCATION)
get_filename_component(HYPHA_FFI_LIBRARY_DIR "${HYPHA_FFI_LIBRARY}" DIRECTORY)
set_target_properties(livox_ros_driver2_node PROPERTIES INSTALL_RPATH "${HYPHA_FFI_LIBRARY_DIR}")

install(TARGETS livox_ros_driver2_node RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/livox_hap")
install(DIRECTORY launch/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/livox_hap")

enable_testing()

# The simulated HAP of the tests (test/lidar_simulator.cpp): plain sockets, no Hypha, no SDK.
add_executable(livox_hap_simulator test/lidar_simulator.cpp)
target_link_libraries(livox_hap_simulator PRIVATE Threads::Threads)
target_compile_features(livox_hap_simulator PRIVATE cxx_std_23)
target_compile_options(livox_hap_simulator PRIVATE -Wall -Wextra -Wpedantic)

add_executable(livox_hap_handover_test test/test_handover.cpp)
target_include_directories(livox_hap_handover_test PRIVATE inc)
target_link_libraries(livox_hap_handover_test PRIVATE Threads::Threads GTest::gtest_main)
target_compile_features(livox_hap_handover_test PRIVATE cxx_std_23)
target_compile_options(livox_hap_handover_test PRIVATE -Wall -Wextra -Wpedantic)
hypha_add_test(livox_hap_handover_test)

add_executable(livox_hap_conversion_test test/test_conversions.cpp)
target_link_libraries(livox_hap_conversion_test PRIVATE livox_hap_lib GTest::gtest_main)
target_compile_options(livox_hap_conversion_test PRIVATE -Wall -Wextra -Wpedantic)
hypha_add_test(livox_hap_conversion_test)

add_executable(livox_hap_config_test test/test_config.cpp)
target_link_libraries(livox_hap_config_test PRIVATE livox_hap_lib GTest::gtest_main)
target_compile_options(livox_hap_config_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(livox_hap_config_test PRIVATE LIVOX_HAP_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/livox_hap.toml")
hypha_add_test(livox_hap_config_test)

# The node on a bus, against the simulated HAP (test/node.toml): one ctest entry for each case. The
# simulator and the SDK use fixed UDP ports, so two of these never run together.
add_executable(livox_hap_driver_test test/test_driver.cpp)
target_link_libraries(livox_hap_driver_test PRIVATE livox_hap_lib GTest::gtest_main)
target_compile_options(livox_hap_driver_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(livox_hap_driver_test PRIVATE
  LIVOX_NODE="$<TARGET_FILE:livox_ros_driver2_node>"
  LIVOX_SIMULATOR="$<TARGET_FILE:livox_hap_simulator>"
  LIVOX_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test"
  LIVOX_WORK_DIR="${CMAKE_CURRENT_BINARY_DIR}")
add_dependencies(livox_hap_driver_test livox_ros_driver2_node livox_hap_simulator)

foreach(case IN ITEMS
    EveryFrameOfTheStreamArrivesWithItsPointsAndStamp
    EveryFrameOfAStreamAtTheRateOfTheLidarArrives
    EveryPointOfAFrameIsWhatTheSimulatorSent
    TheLowDataTypeArrivesInMeters
    TheCustomMessageCarriesTheSameFramesWithOffsetTimes
    EveryImuSampleArrivesWithItsStampAndValues
    TheLidarIsConfiguredAsTheParameterFileSays
    ACommandThatIsNotAcknowledgedIsSentAgain
    UnsynchronisedPointsAreStampedWithTheClockOfTheHost
    ALidarOfAnotherAddressIsNotPublished
    AFrameAboveItsBoundIsRefusedAndTheNodeRunsOn
    ANodeWaitingForItsLidarReportsItsStateAndEndsOnTerminate
    TerminateEndsTheNodeWhileItStreams)
  hypha_add_test(livox_hap_driver_${case} COMMAND livox_hap_driver_test --gtest_filter=DriverTest.${case})
  set_tests_properties(livox_hap_driver_${case} PROPERTIES TIMEOUT 120 RESOURCE_LOCK livox_hap_udp_ports)
endforeach()

# A node refuses a configuration it cannot run: exit 78, never restarted. The cases of
# test/startup_exit_code.cmake change test/node.toml.
foreach(case IN ITEMS missing malformed badvalue unread noip nooutput nohost)
  hypha_add_test(livox_ros_driver2_node_startup_${case} COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:livox_ros_driver2_node>
    -DCASE=${case}
    -DEXPECTED=78
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
    -DCONFIG=${CMAKE_CURRENT_SOURCE_DIR}/test/node.toml
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
  set_tests_properties(livox_ros_driver2_node_startup_${case} PROPERTIES RESOURCE_LOCK livox_hap_udp_ports)
endforeach()
