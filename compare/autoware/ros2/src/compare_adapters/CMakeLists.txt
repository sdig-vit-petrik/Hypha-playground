# The two adapters of the ROS 2 side of the Autoware comparison (compare/autoware/UPSTREAM.md):
#   lvx_replay_node        the lvx_client of the Applanix driver on recorded GSOF records, built from upstream's GSOF types and conversions
#                          (the applanix repository of the workspace) and the port's gsof_from_ros.{hpp,cpp} (staged into vendor/ by build-ros2.sh)
#   isuzu_initializer_node the first pose of the GNSS poser as the initial pose of the EKF, then the EKF's trigger service
cmake_minimum_required(VERSION 3.14)
project(compare_adapters)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(applanix_msgs REQUIRED)
find_package(autoware_sensing_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)

# GeographicLib: the library and its headers (Debian's libgeographiclib-dev), as upstream's applanix_driver finds them
find_path(GeographicLib_INCLUDE_DIR GeographicLib/Config.h)
find_library(GeographicLib_LIBRARIES NAMES Geographic GeographicLib)
if(NOT GeographicLib_INCLUDE_DIR OR NOT GeographicLib_LIBRARIES)
  message(FATAL_ERROR "compare_adapters needs GeographicLib (libgeographiclib-dev)")
endif()

# Upstream's applanix_driver, the sources of the workspace (the applanix repository, at the commit of the ports)
set(APPLANIX_DRIVER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../applanix/applanix_driver" CACHE PATH "applanix_driver of the applanix repository")
if(NOT EXISTS "${APPLANIX_DRIVER_DIR}/src/applanix_driver_ros/conversions.cpp")
  message(FATAL_ERROR "APPLANIX_DRIVER_DIR (${APPLANIX_DRIVER_DIR}) is not applanix_driver")
endif()
if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/vendor/gsof_from_ros.cpp")
  message(FATAL_ERROR "vendor/gsof_from_ros.{hpp,cpp} are staged from ports/applanix_driver/src by compare/autoware/build-ros2.sh")
endif()

add_library(applanix_core STATIC
  ${APPLANIX_DRIVER_DIR}/src/applanix_driver/gsof/message.cpp
  ${APPLANIX_DRIVER_DIR}/src/applanix_driver/gsof/message_parser.cpp
  ${APPLANIX_DRIVER_DIR}/src/applanix_driver/gsof/packet_parser.cpp
  ${APPLANIX_DRIVER_DIR}/src/applanix_driver/gsof/stream_parser.cpp
  ${APPLANIX_DRIVER_DIR}/src/util/status.cpp
  ${APPLANIX_DRIVER_DIR}/src/applanix_driver_ros/conversions.cpp
  vendor/gsof_from_ros.cpp)
set_target_properties(applanix_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(applanix_core PUBLIC ${APPLANIX_DRIVER_DIR}/include vendor)
target_include_directories(applanix_core SYSTEM PUBLIC ${GeographicLib_INCLUDE_DIR})
target_link_libraries(applanix_core PUBLIC ${GeographicLib_LIBRARIES}
  ${applanix_msgs_TARGETS} ${autoware_sensing_msgs_TARGETS})
ament_target_dependencies(applanix_core PUBLIC
  applanix_msgs autoware_sensing_msgs geometry_msgs nav_msgs rclcpp sensor_msgs tf2_geometry_msgs)

add_library(compare_adapters SHARED src/lvx_replay_node.cpp src/isuzu_initializer_node.cpp)
target_include_directories(compare_adapters PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(compare_adapters PRIVATE applanix_core)
ament_target_dependencies(compare_adapters PUBLIC
  applanix_msgs autoware_sensing_msgs geometry_msgs nav_msgs rclcpp rclcpp_components sensor_msgs std_srvs tf2_msgs)

rclcpp_components_register_node(compare_adapters PLUGIN "compare_adapters::LvxReplayNode" EXECUTABLE lvx_replay_node)
rclcpp_components_register_node(compare_adapters PLUGIN "compare_adapters::IsuzuInitializerNode" EXECUTABLE isuzu_initializer_node)

install(TARGETS compare_adapters
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

ament_package()
