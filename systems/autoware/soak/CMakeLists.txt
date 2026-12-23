# The soak run of the Autoware stack: the localization and the perception nodes, the simulator that feeds them and the probe of the
# monitor (README.md). Of the ports only the processes of the run are built, into one directory. Meant for a vehicle SDK (HYPHA_VEHICLE=ON), which has
# no hypha/testing.h; the tests of the simulator and of the monitor run in the project systems/autoware.
# The detector wants its weights when it starts, not here: scripts/fetch-vendor.sh.
#
#   cmake -S systems/autoware/soak -B build/soak -DCMAKE_PREFIX_PATH=<prefix> -DCMAKE_BUILD_TYPE=Release
#   cmake --build build/soak                                 # the processes, in build/soak/bin
#
# Each directory finds the SDK for itself: a second find_package(hypha) in one scope is an error, so this file finds nothing.

cmake_minimum_required(VERSION 3.20)
project(autoware_soak VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/bin")
enable_testing()

foreach(port autoware_map_projection_loader autoware_crop_box_filter autoware_ground_filter autoware_euclidean_cluster autoware_shape_estimation autoware_detected_object_feature_remover autoware_multi_object_tracker autoware_probabilistic_occupancy_grid_map autoware_gyro_odometer autoware_gnss_poser autoware_ekf_localizer autoware_image_transport_decompressor image_proc autoware_yolox autoware_image_projection_based_fusion)
  add_subdirectory(../../../ports/${port} ${CMAKE_CURRENT_BINARY_DIR}/ports/${port} EXCLUDE_FROM_ALL)
endforeach()
add_subdirectory(../app ${CMAKE_CURRENT_BINARY_DIR}/app EXCLUDE_FROM_ALL)
add_subdirectory(simulator)
add_subdirectory(monitor)

# the nodes that the monitor starts: the second column of nodes.txt
file(STRINGS nodes.txt node_lines REGEX "^[^#]")
set(nodes "")
foreach(line ${node_lines})
  string(REGEX REPLACE "^[^ ]+ +([^ ]+) .*$" "\\1" executable "${line}")
  list(APPEND nodes ${executable})
endforeach()
add_custom_target(soak_nodes ALL DEPENDS ${nodes})
