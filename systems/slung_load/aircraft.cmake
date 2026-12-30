# What a single aircraft needs whatever hangs below it: its values, its rotors, its path, its filter, and the messages. Another system
# includes this file (systems/play_catch does) and gets it without the MPC and its solver. hypha and Eigen3 have to be found before.

hypha_generate_messages(
  PACKAGE slung_load_msgs
  MSG_DIR "${CMAKE_CURRENT_LIST_DIR}/msg"
  DEPENDS std_msgs geometry_msgs)

include("${CMAKE_CURRENT_LIST_DIR}/../../ports/hypha_companions/hypha_companions.cmake")

add_library(slung_load_aircraft STATIC)
foreach(source IN ITEMS vehicle rotors hook_trajectory uav_filter aircraft_messages)
  target_sources(slung_load_aircraft PRIVATE ${CMAKE_CURRENT_LIST_DIR}/src/${source}.cpp)
endforeach()
target_include_directories(slung_load_aircraft PUBLIC ${CMAKE_CURRENT_LIST_DIR}/inc)
target_link_libraries(slung_load_aircraft PUBLIC slung_load_msgs hypha_companions hypha::sdk Eigen3::Eigen)
target_compile_features(slung_load_aircraft PUBLIC cxx_std_23)
target_compile_options(slung_load_aircraft PRIVATE -Wall -Wextra -Wpedantic)
