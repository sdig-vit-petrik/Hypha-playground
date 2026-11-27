# mrs_controllers: the FailsafeController of the CTU MRS UAV system as a plain class behind a small
# Controller interface, and a small host that makes it run, built against an installed Hypha SDK.
# Upstream: ctu-mrs/mrs_uav_controllers and ctu-mrs/mrs_uav_managers, branch ros1 (see UPSTREAM.md).
#
#   cmake -S ports/mrs_controllers -B build/mrs_controllers -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/mrs_controllers && ctest --test-dir build/mrs_controllers

cmake_minimum_required(VERSION 3.20)
project(mrs_controllers VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(GTest REQUIRED)

# The messages the controllers use, from the .msg files of ctu-mrs/mrs_msgs (unchanged), and the status
# message of the host.
hypha_generate_messages(PACKAGE mrs_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/msg/mrs_msgs"
  DEPENDS std_msgs geometry_msgs)
hypha_generate_messages(PACKAGE control_host_msgs
  MSG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/msg/control_host_msgs"
  DEPENDS std_msgs mrs_msgs)

# The pieces of mrs_lib the controller uses (attitude converter, cyclic angles, signum, the throttle model)
# and the tf2 LinearMath they stand on. Copies, with the edits of UPSTREAM.md.
add_library(mrs_lib STATIC
  third_party/mrs_lib/src/attitude_converter/attitude_converter.cpp
  third_party/mrs_lib/src/geometry/misc.cpp
  third_party/mrs_lib/src/quadratic_throttle_model/quadratic_throttle_model.cpp
  third_party/mrs_lib/src/utils/utils.cpp)
target_include_directories(mrs_lib PUBLIC third_party/mrs_lib/include third_party/tf2)
target_link_libraries(mrs_lib PUBLIC Eigen3::Eigen mrs_msgs hypha::sdk)
target_compile_features(mrs_lib PUBLIC cxx_std_23)

# The plugin interface and the controller: no ROS, no host, no thread.
add_library(mrs_controllers STATIC
  src/common.cpp
  src/controller_context.cpp
  src/failsafe_controller.cpp)
target_include_directories(mrs_controllers PUBLIC inc)
target_link_libraries(mrs_controllers PUBLIC mrs_lib mrs_msgs hypha::sdk)
target_compile_options(mrs_controllers PRIVATE -Wall -Wextra -Wpedantic)

# The host: a triggered cycle node that owns the controllers.
add_library(control_host_lib STATIC src/control_host.cpp)
target_link_libraries(control_host_lib PUBLIC mrs_controllers control_host_msgs)
target_compile_options(control_host_lib PRIVATE -Wall -Wextra -Wpedantic)

add_executable(control_host src/control_host_main.cpp)
target_link_libraries(control_host PRIVATE control_host_lib)
target_compile_options(control_host PRIVATE -Wall -Wextra -Wpedantic)

# The SDK is a shared library, so an installed binary has to find it.
if(TARGET hypha::ffi)
  get_target_property(HYPHA_FFI_LIBRARY hypha::ffi IMPORTED_LOCATION)
  if(HYPHA_FFI_LIBRARY)
    get_filename_component(HYPHA_FFI_LIBRARY_DIR "${HYPHA_FFI_LIBRARY}" DIRECTORY)
    set_target_properties(control_host PROPERTIES INSTALL_RPATH "${HYPHA_FFI_LIBRARY_DIR}")
  endif()
endif()

install(TARGETS control_host RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/mrs_controllers")

enable_testing()

# The controller as a plain class: the base class, the common helpers, the context and the FailsafeController. No node, no bus.
foreach(unit controller_base common controller_context failsafe_controller)
  add_executable(mrs_controllers_${unit}_test test/test_${unit}.cpp)
  target_link_libraries(mrs_controllers_${unit}_test PRIVATE mrs_controllers GTest::gtest_main)
  target_compile_options(mrs_controllers_${unit}_test PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(mrs_controllers_${unit}_test PRIVATE
    CONTROL_HOST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/control_host.toml")
  hypha_add_test(mrs_controllers_${unit}_test)
endforeach()

# The host's step without a bus: ControlHost through the step harness, on the production parameter file.
add_executable(mrs_controllers_host_step_test test/test_control_host_step.cpp)
target_link_libraries(mrs_controllers_host_step_test PRIVATE control_host_lib GTest::gtest_main)
target_compile_options(mrs_controllers_host_step_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(mrs_controllers_host_step_test PRIVATE
  CONTROL_HOST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/control_host.toml")
hypha_add_test(mrs_controllers_host_step_test)

# The host on the bus, in this process: the output goes out for each uav_state, the inputs and commands arrive.
add_executable(mrs_controllers_host_bus_test test/test_control_host_bus.cpp)
target_link_libraries(mrs_controllers_host_bus_test PRIVATE control_host_lib GTest::gtest_main)
target_compile_options(mrs_controllers_host_bus_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(mrs_controllers_host_bus_test PRIVATE
  CONTROL_HOST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/control_host.toml")
hypha_add_test(mrs_controllers_host_bus_test)

# The starts that are refused: exit 78 (the configuration, never restarted), 2 for a second argument.
foreach(case missing malformed unknowncontroller nocontroller duplicate zerogain badpercentage textrate missingvalue unreadkey noport nomodality
             othermodality zeromass noconstraint secondargument)
  if(case STREQUAL "secondargument")
    set(expected 2)
  else()
    set(expected 78)
  endif()
  hypha_add_test(mrs_controllers_startup_${case} COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:control_host>
    -DCASE=${case}
    -DEXPECTED=${expected}
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}
    -DCONFIG=${CMAKE_CURRENT_SOURCE_DIR}/config/control_host.toml
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/startup_exit_code.cmake)
endforeach()

# The inputs of the run on the bus and of the performance run (test/performance.sh); not a test.
add_executable(control_synthetic_inputs test/synthetic_inputs.cpp)
target_link_libraries(control_synthetic_inputs PRIVATE mrs_msgs hypha::sdk Eigen3::Eigen)
target_compile_features(control_synthetic_inputs PRIVATE cxx_std_23)
target_compile_options(control_synthetic_inputs PRIVATE -Wall -Wextra -Wpedantic)

# The time of update() of the controller and of one step of the host (test/bench_step.cpp); not a test.
add_executable(controller_bench test/bench_step.cpp)
target_link_libraries(controller_bench PRIVATE control_host_lib)
target_compile_options(controller_bench PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(controller_bench PRIVATE
  CONTROL_HOST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/control_host.toml")

# The reference comparison with upstream's FailsafeController on the ROS shim of the Hypha example: only when the
# checkout of the example is named, -DMRS_EXAMPLE_DIR=<path to examples/mrs>. The shim side is built as a
# project of its own (test/reference), in this build directory, and never becomes part of the port.
set(MRS_EXAMPLE_DIR "" CACHE PATH "examples/mrs of a Hypha checkout, for the reference comparison (optional)")
if(MRS_EXAMPLE_DIR)
  include(ExternalProject)
  ExternalProject_Add(mrs_reference
    SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/test/reference"
    BINARY_DIR "${CMAKE_CURRENT_BINARY_DIR}/reference"
    CMAKE_ARGS -DCMAKE_PREFIX_PATH=${CMAKE_PREFIX_PATH} -DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}
               -DMRS_EXAMPLE_DIR=${MRS_EXAMPLE_DIR}
    BUILD_COMMAND ${CMAKE_COMMAND} --build <BINARY_DIR> --target reference_failsafe_controller
    INSTALL_COMMAND ""
    BUILD_ALWAYS 0)

  add_executable(mrs_controllers_reference_comparison test/test_reference_comparison.cpp)
  target_link_libraries(mrs_controllers_reference_comparison PRIVATE mrs_controllers GTest::gtest_main)
  target_compile_options(mrs_controllers_reference_comparison PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(mrs_controllers_reference_comparison PRIVATE
    REFERENCE_EXECUTABLE="${CMAKE_CURRENT_BINARY_DIR}/reference/reference_failsafe_controller"
    REFERENCE_PARAMETERS="${CMAKE_CURRENT_SOURCE_DIR}/test/reference/reference.toml")
  add_dependencies(mrs_controllers_reference_comparison mrs_reference)
  hypha_add_test(mrs_controllers_reference_comparison)
endif()
