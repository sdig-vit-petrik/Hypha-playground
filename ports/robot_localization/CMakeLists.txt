# robot_localization: the ROS 1 extended Kalman filter as a hypha port, built against an
# installed Hypha SDK. Upstream: cra-ros-pkg/robot_localization, noetic-devel (see UPSTREAM.md).
#
#   cmake -S ports/robot_localization -B build/robot_localization -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/robot_localization && ctest --test-dir build/robot_localization

cmake_minimum_required(VERSION 3.20)
project(robot_localization VERSION 2.7.7 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Boost REQUIRED)
find_package(GTest REQUIRED)

# The filter core: the EKF and its base class. Logic files of upstream, unchanged except
# the edits of UPSTREAM.md. The angles header is a copy of the ROS angles package (BSD).
add_library(robot_localization_core STATIC
  src/ekf.cpp
  src/filter_base.cpp
  src/filter_utilities.cpp)
target_include_directories(robot_localization_core PUBLIC inc third_party/angles)
target_link_libraries(robot_localization_core PUBLIC Eigen3::Eigen Boost::headers)
target_compile_features(robot_localization_core PUBLIC cxx_std_23)
target_compile_options(robot_localization_core PRIVATE -Wall -Wextra -Wpedantic)

# The node: the cycle node RosEkf, the measurement preparation and the transform lookups. The tf2
# LinearMath headers are a copy of the ROS tf2 package (see UPSTREAM.md).
add_library(robot_localization_node STATIC
  src/ros_filter.cpp
  src/measurement_preparation.cpp
  src/ros_filter_utilities.cpp)
target_include_directories(robot_localization_node PUBLIC inc third_party)
target_link_libraries(robot_localization_node PUBLIC robot_localization_core hypha::sdk)
target_compile_features(robot_localization_node PUBLIC cxx_std_23)
target_compile_options(robot_localization_node PRIVATE -Wall -Wextra -Wpedantic)

add_executable(ekf_localization_node src/ekf_localization_node.cpp)
target_link_libraries(ekf_localization_node PRIVATE robot_localization_node)
target_compile_options(ekf_localization_node PRIVATE -Wall -Wextra -Wpedantic)

# The SDK is a shared library, so an installed binary has to find it.
if(TARGET hypha::ffi)
  get_target_property(HYPHA_FFI_LIBRARY hypha::ffi IMPORTED_LOCATION)
  if(HYPHA_FFI_LIBRARY)
    get_filename_component(HYPHA_FFI_LIBRARY_DIR "${HYPHA_FFI_LIBRARY}" DIRECTORY)
    set_target_properties(ekf_localization_node PROPERTIES INSTALL_RPATH "${HYPHA_FFI_LIBRARY_DIR}")
  endif()
endif()

install(TARGETS ekf_localization_node RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/robot_localization")

enable_testing()

add_executable(robot_localization_filter_base_test test/test_filter_base.cpp)
target_link_libraries(robot_localization_filter_base_test PRIVATE robot_localization_core GTest::gtest_main)
target_compile_options(robot_localization_filter_base_test PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME robot_localization_filter_base_test COMMAND robot_localization_filter_base_test)

# The step tests of the node: RosEkf through the step harness, no bus.
add_executable(robot_localization_interfaces_test test/test_ekf_localization_node_interfaces.cpp)
target_link_libraries(robot_localization_interfaces_test PRIVATE robot_localization_node GTest::gtest_main)
target_compile_options(robot_localization_interfaces_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(robot_localization_interfaces_test PRIVATE
  EKF_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/ekf_localization_node_test.toml")
hypha_add_test(robot_localization_interfaces_test)

# The EKF test of upstream (test_ekf.cpp): the node's queue and the filter, through RosEkf.
add_executable(robot_localization_ekf_test test/test_ekf.cpp)
target_link_libraries(robot_localization_ekf_test PRIVATE robot_localization_node GTest::gtest_main)
target_compile_options(robot_localization_ekf_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(robot_localization_ekf_test PRIVATE
  EKF_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/ekf_localization_node_test.toml")
hypha_add_test(robot_localization_ekf_test)

# The step of the node, input by input: verdicts, stamps, 2D mode, set_pose, the parameter file.
add_executable(robot_localization_step_test test/test_ekf_step.cpp)
target_link_libraries(robot_localization_step_test PRIVATE robot_localization_node GTest::gtest_main)
target_compile_options(robot_localization_step_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(robot_localization_step_test PRIVATE
  EKF_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/ekf_localization_node_test.toml")
hypha_add_test(robot_localization_step_test)

# The node on the bus, in this process: the outputs the harness leaves disabled, the transforms of /tf.
add_executable(robot_localization_bus_test test/test_ekf_bus.cpp)
target_link_libraries(robot_localization_bus_test PRIVATE robot_localization_node GTest::gtest_main)
target_compile_options(robot_localization_bus_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(robot_localization_bus_test PRIVATE
  EKF_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/ekf_localization_node_test.toml")
hypha_add_test(robot_localization_bus_test)

# The starts that are refused: exit 78 (the configuration, never restarted), 2 for a second argument.
foreach(case missing malformed notable textnumber smooth unreadkey secondargument)
  if(case STREQUAL "secondargument")
    set(expected 2)
  else()
    set(expected 78)
  endif()
  hypha_add_test(robot_localization_startup_${case} COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:ekf_localization_node>
    -DCASE=${case}
    -DEXPECTED=${expected}
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
    -DCONFIG=${CMAKE_CURRENT_SOURCE_DIR}/config/ekf_localization_node.toml
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
endforeach()

# The synthetic inputs of the performance run (test/performance.sh); not a test.
add_executable(ekf_synthetic_inputs test/synthetic_inputs.cpp)
target_link_libraries(ekf_synthetic_inputs PRIVATE hypha::sdk)
target_compile_features(ekf_synthetic_inputs PRIVATE cxx_std_23)
target_compile_options(ekf_synthetic_inputs PRIVATE -Wall -Wextra -Wpedantic)
