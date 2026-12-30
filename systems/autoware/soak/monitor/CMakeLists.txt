# The monitor of the soak run: soak_probe, the node that reads the bus of the run and writes a line a minute, and soak.py, which starts the nodes,
# samples them and judges the data (python3, no build). Part of the projects systems/autoware and systems/autoware/soak.
#
#   python3 -m unittest discover -s systems/autoware/soak/monitor/test          (test_run.py needs Linux, for /proc)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)

# The messages, from the directories that the ports share (one build may hold them all).
set(PORTS "${CMAKE_CURRENT_SOURCE_DIR}/../../../../ports")
hypha_generate_messages(PACKAGE unique_identifier_msgs MSG_DIR "${PORTS}/unique_identifier_msgs/msg")
hypha_generate_messages(
  PACKAGE autoware_perception_msgs
  MSG_DIR "${PORTS}/autoware_perception_msgs/msg"
  DEPENDS std_msgs geometry_msgs unique_identifier_msgs)
hypha_generate_messages(
  PACKAGE tier4_perception_msgs
  MSG_DIR "${PORTS}/tier4_perception_msgs/msg"
  DEPENDS std_msgs sensor_msgs autoware_perception_msgs)

include("${PORTS}/hypha_companions/hypha_companions.cmake")

add_library(soak_probe_core STATIC src/checks.cpp src/soak_probe_node.cpp)
target_include_directories(soak_probe_core PUBLIC inc)
target_link_libraries(soak_probe_core PUBLIC autoware_perception_msgs tier4_perception_msgs hypha_companions hypha::sdk)
target_compile_features(soak_probe_core PUBLIC cxx_std_23)
target_compile_options(soak_probe_core PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(soak_probe src/soak_probe.cpp)
target_link_libraries(soak_probe PRIVATE soak_probe_core)
target_compile_options(soak_probe PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS soak_probe RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(FILES config/soak_probe.toml DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/soak_probe")

if(HYPHA_VEHICLE)
  return()
endif()

find_package(GTest REQUIRED)

add_executable(soak_probe_test test/test_checks.cpp test/test_soak_probe.cpp)
target_link_libraries(soak_probe_test PRIVATE soak_probe_core GTest::gtest_main)
target_compile_options(soak_probe_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(soak_probe_test PRIVATE SOAK_PROBE_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/soak_probe.toml")
hypha_add_test(soak_probe_test)
set_tests_properties(soak_probe_test PROPERTIES LABELS autoware)
