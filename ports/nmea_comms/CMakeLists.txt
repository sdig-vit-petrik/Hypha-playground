# nmea_comms: NMEA sentences between a serial port or a TCP socket and nmea_msgs/Sentence
# topics, built against an installed Hypha SDK.
#
#   cmake -S ports/nmea_comms -B build/nmea_comms -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/nmea_comms && ctest --test-dir build/nmea_comms

cmake_minimum_required(VERSION 3.20)
project(nmea_comms VERSION 1.2.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
find_package(GTest REQUIRED)

# nmea_msgs/Sentence, copied from the nmea_msgs master branch (UPSTREAM.md).
hypha_generate_messages(
  PACKAGE nmea_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/msg"
  DEPENDS std_msgs)

# The reader and the writer shared by both nodes.
add_library(nmea_comms_lib STATIC src/rx.cpp src/tx.cpp)
target_include_directories(nmea_comms_lib PUBLIC inc)
target_link_libraries(nmea_comms_lib PUBLIC hypha::sdk nmea_msgs)
target_compile_features(nmea_comms_lib PRIVATE cxx_std_23)
target_compile_options(nmea_comms_lib PRIVATE -Wall -Wextra -Wpedantic)

add_executable(nmea_serial_node src/serial_node.cpp)
target_link_libraries(nmea_serial_node PRIVATE nmea_comms_lib)
target_compile_features(nmea_serial_node PRIVATE cxx_std_23)
target_compile_options(nmea_serial_node PRIVATE -Wall -Wextra -Wpedantic)

add_executable(nmea_socket_node src/socket_node.cpp)
target_link_libraries(nmea_socket_node PRIVATE nmea_comms_lib)
target_compile_features(nmea_socket_node PRIVATE cxx_std_23)
target_compile_options(nmea_socket_node PRIVATE -Wall -Wextra -Wpedantic)

# The SDK is a shared library, so an installed binary has to find it.
if(TARGET hypha::ffi)
  get_target_property(HYPHA_FFI_LIBRARY hypha::ffi IMPORTED_LOCATION)
  if(HYPHA_FFI_LIBRARY)
    get_filename_component(HYPHA_FFI_LIBRARY_DIR "${HYPHA_FFI_LIBRARY}" DIRECTORY)
    set_target_properties(nmea_serial_node nmea_socket_node PROPERTIES
      INSTALL_RPATH "${HYPHA_FFI_LIBRARY_DIR}")
  endif()
endif()

install(TARGETS nmea_serial_node nmea_socket_node RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/nmea_comms")
install(DIRECTORY launch/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/nmea_comms")

enable_testing()

add_executable(nmea_comms_test test/test_nmea_comms.cpp)
target_include_directories(nmea_comms_test PRIVATE inc)
target_link_libraries(nmea_comms_test PRIVATE hypha::sdk nmea_msgs GTest::gtest_main)
target_compile_features(nmea_comms_test PRIVATE cxx_std_23)
target_compile_options(nmea_comms_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(nmea_comms_test PRIVATE
  NMEA_SERIAL_NODE="$<TARGET_FILE:nmea_serial_node>"
  NMEA_SOCKET_NODE="$<TARGET_FILE:nmea_socket_node>"
  NMEA_COMMS_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config"
  NMEA_COMMS_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test")

# The gtest cases of test_nmea_comms.cpp, one ctest entry for each group.
hypha_add_test(nmea_socket_rx COMMAND nmea_comms_test --gtest_filter=NMEASocketTest.basic_rx_test)
hypha_add_test(nmea_socket_multi_rx COMMAND nmea_comms_test --gtest_filter=NMEASocketTest.multi_rx_test)
hypha_add_test(nmea_socket_tx COMMAND nmea_comms_test --gtest_filter=NMEASocketTest.basic_tx_test)
hypha_add_test(nmea_socket_replay COMMAND nmea_comms_test --gtest_filter=NMEASocketTest.replay_count_and_order)
hypha_add_test(nmea_socket_replay_text COMMAND nmea_comms_test --gtest_filter=NMEASocketTest.replayed_sentence_is_the_sentence_alone)
hypha_add_test(nmea_serial_replay COMMAND nmea_comms_test --gtest_filter=NMEASerialTest.replay_count_and_order)
hypha_add_test(nmea_serial_replay_text COMMAND nmea_comms_test --gtest_filter=NMEASerialTest.replayed_sentence_is_the_sentence_alone)
hypha_add_test(nmea_serial_tx COMMAND nmea_comms_test --gtest_filter=NMEASerialTest.tx_reaches_the_device)

# A node refuses a configuration it cannot run: exit 78, never restarted.
foreach(node nmea_serial_node nmea_socket_node)
  foreach(case missing malformed noports)
    hypha_add_test(${node}_startup_${case} COMMAND ${CMAKE_COMMAND}
      -DNODE=$<TARGET_FILE:${node}>
      -DCASE=${case}
      -DEXPECTED=78
      -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
      -DCONFIG=${CMAKE_CURRENT_SOURCE_DIR}/config/${node}.toml
      -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
  endforeach()
endforeach()
