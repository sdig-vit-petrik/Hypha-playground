# arena_camera: the LUCID Vision Labs camera driver node (arena_camera_ros v1.5), built against an
# installed Hypha SDK and the Arena SDK, or against the test double of the Arena API.
#
#   cmake -S ports/arena_camera -B build/arena_camera -DCMAKE_PREFIX_PATH=<prefix> [-DARENA_SDK_ROOT=<Arena SDK>]
#   cmake --build build/arena_camera && ctest --test-dir build/arena_camera
#
# Without ARENA_SDK_ROOT the node is built against test/fake_arena, a simulated camera. Such a
# build runs the tests and the measurements and is never installed.

cmake_minimum_required(VERSION 3.25)
project(arena_camera VERSION 1.5.0 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
find_package(Threads REQUIRED)

set(ARENA_SDK_ROOT "" CACHE PATH "The Arena SDK; empty builds against the test double of test/fake_arena")
include(cmake/ArenaSdk.cmake)

# The seven setter services of upstream's camera_control_msgs (copied unchanged), and the service of
# camera_info_manager, sensor_msgs/SetCameraInfo (ros/common_msgs, copied unchanged), which the SDK does
# not ship. A standard package cannot be extended (hypha_generate_messages refuses a package named
# sensor_msgs), so it is arena_camera_msgs/SetCameraInfo here, with the definition of ROS: the type
# name differs, the definition does not.
hypha_generate_messages(
  PACKAGE camera_control_msgs
  SRV_DIR "${CMAKE_CURRENT_SOURCE_DIR}/srv/camera_control_msgs"
  DEPENDS sensor_msgs)
hypha_generate_messages(
  PACKAGE arena_camera_msgs
  SRV_DIR "${CMAKE_CURRENT_SOURCE_DIR}/srv/arena_camera_msgs"
  DEPENDS sensor_msgs)

# The driver without its main: the camera, the parameters and the node, for the executable and for
# the tests. sensor_msgs/image_encodings.h of upstream is in inc/sensor_msgs, as it replaced the
# header of ROS there.
add_library(arena_camera_lib STATIC
  src/arena_camera_node.cpp
  src/arena_device.cpp
  src/camera_info.cpp
  src/camera_parameter.cpp
  src/encoding_conversions.cpp)
target_include_directories(arena_camera_lib PUBLIC inc)
target_link_libraries(arena_camera_lib PUBLIC hypha::sdk arena_sdk camera_control_msgs arena_camera_msgs Threads::Threads)
target_compile_features(arena_camera_lib PUBLIC cxx_std_23)
# arena_device.cpp keeps comparisons of upstream between size_t and the int64_t of the camera.
target_compile_options(arena_camera_lib PRIVATE -Wall -Wextra -Wpedantic -Wno-sign-compare)

add_executable(arena_camera_node src/main.cpp)
target_link_libraries(arena_camera_node PRIVATE arena_camera_lib)
target_compile_options(arena_camera_node PRIVATE -Wall -Wextra -Wpedantic)

# The SDK is a shared library, so an installed binary has to find it.
get_target_property(HYPHA_FFI_LIBRARY hypha::ffi IMPORTED_LOCATION)
get_filename_component(HYPHA_FFI_LIBRARY_DIR "${HYPHA_FFI_LIBRARY}" DIRECTORY)
set_target_properties(arena_camera_node PROPERTIES INSTALL_RPATH "${HYPHA_FFI_LIBRARY_DIR}")

install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/arena_camera")
install(DIRECTORY launch/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/arena_camera")
if(ARENA_SDK_ROOT)
  install(TARGETS arena_camera_node RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
endif()

if(NOT ARENA_SDK_ROOT)
  include(test/tests.cmake)
endif()
