# The companions of the ports: header-only C++ on Hypha's public SDK that Hypha shipped as opt-in headers until
# Hypha #550 (TF, DiagnosticUpdater, camera calibration, the worker sleep, Handover) or #555 (CycleTimer, in
# <hypha/companions/cycle_timer.h>), and ROS 1's sensor_msgs
# helpers (point_cloud2_iterator.h, image_encodings.h, distortion_models.h). The include paths are those the SDK
# installed: <hypha/tf/transforms.h>, <hypha/diagnostic_updater.h>, <sensor_msgs/point_cloud2_iterator.h>.
#
#   include("${CMAKE_CURRENT_SOURCE_DIR}/../hypha_companions/hypha_companions.cmake")
#   target_link_libraries(<target> PUBLIC hypha_companions hypha::sdk)
#
# hypha_companions names no SDK target: the including project links hypha::sdk itself. <hypha/tf/replay.h>
# needs hypha::testing_mcap as well. One include per project; a system that adds several ports includes it once
# per port, and the target is made once.

if(NOT TARGET hypha_companions)
  add_library(hypha_companions INTERFACE)
  target_include_directories(hypha_companions INTERFACE "${CMAKE_CURRENT_LIST_DIR}/include")
  # ROS's own files, as upstream wrote them: no warnings of the ports' flags
  target_include_directories(hypha_companions SYSTEM INTERFACE "${CMAKE_CURRENT_LIST_DIR}/third_party/common_msgs/include")
  target_compile_features(hypha_companions INTERFACE cxx_std_23)
endif()
