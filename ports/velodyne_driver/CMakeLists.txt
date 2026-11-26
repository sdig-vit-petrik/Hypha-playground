# velodyne_driver: the Velodyne 3D LIDAR driver of ros-drivers/velodyne (master), as a
# hypha::ApplicationNode with one worker thread for the blocking packet reads. Built against
# an installed Hypha SDK and nothing else from the Hypha tree.
#
#   cmake -S ports/velodyne_driver -B build/velodyne_driver -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/velodyne_driver && ctest --test-dir build/velodyne_driver

cmake_minimum_required(VERSION 3.20)
project(velodyne_driver VERSION 1.7.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
find_package(GTest REQUIRED)

# libpcap ships no CMake package config; macOS provides its header and library in the SDK.
find_path(PCAP_INCLUDE_DIR pcap.h REQUIRED)
find_library(PCAP_LIBRARY pcap REQUIRED)

# The driver publishes velodyne_msgs/VelodyneScan, so the port owns the two .msg files.
hypha_generate_messages(
  PACKAGE velodyne_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/msg"
  DEPENDS std_msgs)

# compile the driver and input library
add_library(velodyne_input src/lib/input.cc)
target_include_directories(velodyne_input PUBLIC include ${PCAP_INCLUDE_DIR})
target_link_libraries(velodyne_input PUBLIC hypha::sdk velodyne_msgs ${PCAP_LIBRARY})
target_compile_features(velodyne_input PRIVATE cxx_std_23)
target_compile_options(velodyne_input PRIVATE -Wall -Wextra -Wpedantic)

# build the driver node
add_executable(velodyne_node src/driver/velodyne_node.cc src/driver/driver.cc)
target_link_libraries(velodyne_node PRIVATE velodyne_input)
target_compile_features(velodyne_node PRIVATE cxx_std_23)
target_compile_options(velodyne_node PRIVATE -Wall -Wextra -Wpedantic)

# The SDK is a shared library, so an installed binary has to find it.
if(TARGET hypha::ffi)
  get_target_property(HYPHA_FFI_LIBRARY hypha::ffi IMPORTED_LOCATION)
  if(HYPHA_FFI_LIBRARY)
    get_filename_component(HYPHA_FFI_LIBRARY_DIR "${HYPHA_FFI_LIBRARY}" DIRECTORY)
    set_target_properties(velodyne_node PROPERTIES INSTALL_RPATH "${HYPHA_FFI_LIBRARY_DIR}")
  endif()
endif()

install(TARGETS velodyne_node RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/velodyne_driver")

enable_testing()

# unit tests: the time conversion of the GPS stamps (upstream: time_test)
add_executable(time_test tests/timeconversiontest.cpp)
target_include_directories(time_test PRIVATE include)
target_link_libraries(time_test PRIVATE hypha::sdk GTest::gtest)
target_compile_features(time_test PRIVATE cxx_std_23)
hypha_add_test(time_test)

# the hertz tests (upstream: pcap_node_hertz, pcap_32e_node_hertz, pcap_vlp16_node_hertz):
# velodyne_node on a generated capture, the scan rate measured by a hypha node of the test
add_executable(velodyne_node_hertz_test tests/velodyne_node_hertz_test.cpp)
target_link_libraries(velodyne_node_hertz_test PRIVATE hypha::sdk velodyne_msgs GTest::gtest)
target_compile_features(velodyne_node_hertz_test PRIVATE cxx_std_23)
target_compile_definitions(velodyne_node_hertz_test PRIVATE
  VELODYNE_NODE_EXECUTABLE="$<TARGET_FILE:velodyne_node>"
  VELODYNE_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/tests/velodyne_node_test.toml")
hypha_add_test(pcap_node_hertz COMMAND velodyne_node_hertz_test 64E)
hypha_add_test(pcap_32e_node_hertz COMMAND velodyne_node_hertz_test 32E)
hypha_add_test(pcap_vlp16_node_hertz COMMAND velodyne_node_hertz_test VLP16)

# a parameter file that is missing or malformed, or one without the output table, ends the node
# with exit 78, which a supervisor never restarts
foreach(case IN ITEMS missing malformed noports)
  hypha_add_test(velodyne_node_startup_${case}
    COMMAND ${CMAKE_COMMAND}
      -DNODE=$<TARGET_FILE:velodyne_node>
      -DCASE=${case}
      -DCONFIG=${CMAKE_CURRENT_SOURCE_DIR}/config/velodyne_node.toml
      -DEXPECTED=78
      -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
      -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/startup_exit_code.cmake")
endforeach()
