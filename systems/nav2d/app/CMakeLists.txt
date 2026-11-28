# The nodes that are the system's own: the mission, and the stand-in for map_server.
include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)

add_library(nav2d_mission_core STATIC src/mission.cpp)
target_include_directories(nav2d_mission_core PUBLIC inc)
target_link_libraries(nav2d_mission_core PUBLIC hypha::sdk move_base_msgs)
target_compile_features(nav2d_mission_core PUBLIC cxx_std_23)
target_compile_options(nav2d_mission_core PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(nav2d_mission src/mission_node.cpp)
target_link_libraries(nav2d_mission PRIVATE nav2d_mission_core)

hypha_add_node(nav2d_map src/nav2d_map.cpp)
hypha_add_node(nav2d_model src/nav2d_model.cpp)

install(TARGETS nav2d_mission nav2d_map nav2d_model RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
