# The soak simulator: the sensors of a vehicle that drives round a closed road for ever, and the truth of it, in three processes. It stands in for a
# recorded drive in the soak test of the stack. Part of the projects systems/autoware and systems/autoware/soak, which hold the ports that the tests run.
#
# The tests step the node without a bus (hypha/testing.h, which the vehicle build of the SDK does not have), and run the GNSS poser and the ground
# filter of the stack on what it sends.

include(GNUInstallDirs)

set(PORTS "${CMAKE_CURRENT_SOURCE_DIR}/../../../../ports")

find_package(hypha CONFIG REQUIRED)

# GeographicLib, as the GNSS poser finds it (its CMakeLists.txt): header and library, no config file.
find_path(GeographicLib_INCLUDE_DIR GeographicLib/Config.h PATH_SUFFIXES GeographicLib)
find_library(GeographicLib_LIBRARIES NAMES GeographicLib Geographic)
if(NOT GeographicLib_INCLUDE_DIR OR NOT GeographicLib_LIBRARIES)
  message(FATAL_ERROR "soak_simulator needs GeographicLib: brew install geographiclib, libgeographiclib-dev")
endif()

# The messages, from the directories that the ports share (one build may hold them all).
hypha_generate_messages(PACKAGE unique_identifier_msgs MSG_DIR "${PORTS}/unique_identifier_msgs/msg")
hypha_generate_messages(
  PACKAGE autoware_perception_msgs
  MSG_DIR "${PORTS}/autoware_perception_msgs/msg"
  DEPENDS std_msgs geometry_msgs unique_identifier_msgs)
hypha_generate_messages(
  PACKAGE autoware_sensing_msgs
  MSG_DIR "${PORTS}/autoware_sensing_msgs/msg"
  DEPENDS std_msgs geometry_msgs)

find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)  # as the ports of the cameras have it; only the code of the cameras links it

add_library(soak_simulator_core STATIC
  src/route.cpp src/terrain.cpp src/scene.cpp src/city.cpp src/ray_grid.cpp src/world.cpp src/lidar.cpp src/soak_simulator.cpp src/soak_lidar.cpp)
target_include_directories(soak_simulator_core PUBLIC inc)
target_include_directories(soak_simulator_core SYSTEM PUBLIC ${GeographicLib_INCLUDE_DIR})
target_link_libraries(soak_simulator_core PUBLIC hypha::sdk autoware_perception_msgs autoware_sensing_msgs ${GeographicLib_LIBRARIES})

add_library(soak_cameras_core STATIC src/camera.cpp src/camera_set.cpp src/pictures.cpp src/soak_cameras.cpp)
target_include_directories(soak_cameras_core SYSTEM PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(soak_cameras_core PUBLIC soak_simulator_core ${OpenCV_LIBS})

foreach(core soak_simulator_core soak_cameras_core)
  target_compile_features(${core} PUBLIC cxx_std_23)
  target_compile_options(${core} PRIVATE -Wall -Wextra -Wpedantic)
endforeach()

foreach(process simulator lidar cameras)
  hypha_add_node(autoware_soak_${process} src/autoware_soak_${process}.cpp)
  target_compile_options(autoware_soak_${process} PRIVATE -Wall -Wextra -Wpedantic)
  install(TARGETS autoware_soak_${process} RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
endforeach()
target_link_libraries(autoware_soak_simulator PRIVATE soak_simulator_core)
target_link_libraries(autoware_soak_lidar PRIVATE soak_simulator_core)
target_link_libraries(autoware_soak_cameras PRIVATE soak_cameras_core)

# The scene as JSON, for render/render.py.
add_executable(autoware_soak_scene src/autoware_soak_scene.cpp)
target_link_libraries(autoware_soak_scene PRIVATE soak_cameras_core)
target_compile_options(autoware_soak_scene PRIVATE -Wall -Wextra -Wpedantic)

install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/autoware_soak_simulator")

if(NOT HYPHA_VEHICLE)
  add_subdirectory(test)
endif()
