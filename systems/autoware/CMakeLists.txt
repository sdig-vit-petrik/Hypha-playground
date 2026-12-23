# autoware: the Autoware stack of the ports as one system: the camera chain (decompressor, rectify, resize) and the perception chain (crop box, ground filter, clustering, shape estimation, feature remover, tracker, occupancy grid map) and
# the localization chain (the Applanix driver, the map projection loader, the GNSS poser, the gyro odometer and the EKF) on the Isuzu bag, the launch of them, and the McapReplay regression
# tests of the chains over a slice of the bag. The nodes themselves are the ports; this project builds their libraries for
# the tests (not their executables, nor their own tests: run ctest with -L autoware).
#
#   cmake -S systems/autoware -B build/autoware -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/autoware && ctest --test-dir build/autoware -L autoware
#
# Each directory finds the SDK for itself: a second find_package(hypha) in one scope is an error, so
# this file finds nothing.

cmake_minimum_required(VERSION 3.20)
project(autoware VERSION 0.1.0 LANGUAGES CXX)

enable_testing()

foreach(port applanix_driver autoware_map_projection_loader autoware_crop_box_filter autoware_ground_filter autoware_euclidean_cluster autoware_shape_estimation autoware_detected_object_feature_remover autoware_multi_object_tracker autoware_probabilistic_occupancy_grid_map autoware_gyro_odometer autoware_gnss_poser autoware_ekf_localizer autoware_image_transport_decompressor image_proc autoware_yolox autoware_image_projection_based_fusion)
  add_subdirectory(../../ports/${port} ${CMAKE_CURRENT_BINARY_DIR}/ports/${port} EXCLUDE_FROM_ALL)
endforeach()

add_subdirectory(app)
add_subdirectory(test)
add_subdirectory(soak/simulator)
add_subdirectory(soak/monitor)
