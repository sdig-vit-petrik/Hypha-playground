# The shim-hosted FailsafeController, for the reference comparison of the port only (test/test_reference_comparison.cpp).
# Never part of the port: it compiles upstream's failsafe_controller.cpp and common.cpp against the ROS shim of the Hypha
# example examples/mrs, a checkout the caller names with -DMRS_EXAMPLE_DIR=<path to examples/mrs>. No path of it is
# written in a file of the port.
#
#   cmake -S ports/mrs_controllers/test/reference -B build/mrs_controllers/reference \
#     -DCMAKE_PREFIX_PATH=<prefix> -DMRS_EXAMPLE_DIR=<path>

cmake_minimum_required(VERSION 3.20)
project(mrs_failsafe_controller_reference LANGUAGES CXX)

find_package(hypha CONFIG REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

set(MRS_EXAMPLE_DIR "" CACHE PATH "the examples/mrs directory of a Hypha checkout")
if(NOT EXISTS "${MRS_EXAMPLE_DIR}/CMakeLists.txt")
  message(FATAL_ERROR "MRS_EXAMPLE_DIR names no examples/mrs directory: '${MRS_EXAMPLE_DIR}'")
endif()

# Only what the executable links is built: the example's targets stay out of ALL.
add_subdirectory("${MRS_EXAMPLE_DIR}" example EXCLUDE_FROM_ALL)

add_executable(reference_failsafe_controller
  reference_failsafe_controller.cpp
  "${MRS_EXAMPLE_DIR}/upstream/mrs_uav_controllers/src/failsafe_controller.cpp"
  "${MRS_EXAMPLE_DIR}/upstream/mrs_uav_controllers/src/common.cpp")
target_include_directories(reference_failsafe_controller PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(reference_failsafe_controller PRIVATE mrs_upstream_includes)
