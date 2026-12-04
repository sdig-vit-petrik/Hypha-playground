# amcl: the ROS 1 adaptive Monte Carlo localization (ros-planning/navigation) as one triggered
# hypha::CycleNode, built against an installed Hypha SDK. The particle filter, the map and the sensor
# models are upstream's C and C++, unchanged; the node is rewritten on the cycle API.
#
#   cmake -S ports/amcl -B build/amcl -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/amcl && ctest --test-dir build/amcl

cmake_minimum_required(VERSION 3.20)
project(amcl VERSION 1.17.3 LANGUAGES C CXX)

include(GNUInstallDirs)
include(CheckSymbolExists)

find_package(hypha CONFIG REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")
find_package(GTest REQUIRED)

check_symbol_exists(drand48 stdlib.h HAVE_DRAND48)

# The type of the service static_map: map_server's (the same definition, the same package name, so the
# same type on the bus).
hypha_generate_messages(
  PACKAGE map_server_msgs
  SRV_DIR "${CMAKE_CURRENT_SOURCE_DIR}/srv"
  DEPENDS nav_msgs)

# Upstream's libraries: the particle filter, the map with its ray casting and distance transform,
# and the odometry and laser models.
add_library(amcl_pf STATIC
  src/amcl/pf/pf.c
  src/amcl/pf/pf_kdtree.c
  src/amcl/pf/pf_pdf.c
  src/amcl/pf/pf_vector.c
  src/amcl/pf/eig3.c)
add_library(amcl_map STATIC
  src/amcl/map/map.c
  src/amcl/map/map_cspace.cpp
  src/amcl/map/map_range.c
  src/amcl/map/map_store.c)
add_library(amcl_sensors STATIC
  src/amcl/sensors/amcl_sensor.cpp
  src/amcl/sensors/amcl_odom.cpp
  src/amcl/sensors/amcl_laser.cpp)
foreach(library amcl_pf amcl_map amcl_sensors)
  target_include_directories(${library} PUBLIC inc)
  target_link_libraries(${library} PUBLIC m)
  if(HAVE_DRAND48)
    target_compile_definitions(${library} PUBLIC HAVE_DRAND48)
  endif()
  set_target_properties(${library} PROPERTIES POSITION_INDEPENDENT_CODE ON)
endforeach()
target_link_libraries(amcl_sensors PUBLIC amcl_map amcl_pf)
target_compile_features(amcl_sensors PUBLIC cxx_std_23)
target_compile_features(amcl_map PRIVATE cxx_std_23)

add_library(amcl_core STATIC src/amcl_node.cpp)
target_link_libraries(amcl_core PUBLIC hypha_companions hypha::sdk amcl_sensors map_server_msgs)
# the services as request and reply topics (the header the ports share)
target_include_directories(amcl_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../request_reply/inc)
target_compile_features(amcl_core PUBLIC cxx_std_23)
target_compile_options(amcl_core PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(amcl src/amcl_main.cpp)
target_link_libraries(amcl PRIVATE amcl_core)
target_compile_options(amcl PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS amcl RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/amcl")

enable_testing()

# The parameters of the tests, and the shipped file's check.
function(amcl_test name source)
  add_executable(${name} ${source})
  target_link_libraries(${name} PRIVATE amcl_core GTest::gtest_main)
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(${name} PRIVATE
    AMCL_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/amcl_test.toml"
    AMCL_SHIPPED_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/amcl.toml")
  hypha_add_test(${name})
endfunction()

# Upstream's libraries, by hand.
amcl_test(amcl_libs_test test/test_amcl_libs.cpp)
amcl_test(amcl_step_test test/test_amcl_step.cpp)
amcl_test(amcl_bus_test test/test_amcl_bus.cpp)
