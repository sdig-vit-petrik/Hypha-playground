#!/usr/bin/env bash
# usage: fetch-vendor.sh
#
# Fetches the vendor SDKs that hesai_lidar and livox_hap build from source, the UR5e model
# that ur5e_demo simulates, and the Autoware sources the autoware_* ports are taken from, into
# .upstream/, each at the commit its port was written against. A directory that exists is kept.
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

fetch() { # <directory under .upstream> <url> <commit>
  local dir="$root/.upstream/$1"
  [ -d "$dir" ] && return
  git init -q "$dir"
  git -C "$dir" fetch -q --depth 1 "$2" "$3"
  git -C "$dir" -c advice.detachedHead=false checkout -q FETCH_HEAD
  echo "fetch-vendor.sh: $1 at $3"
}

patch_tree() { # <directory under .upstream> <patch, from the repository root>: applied once, also to a tree fetched before
  local dir="$root/.upstream/$1" patch="$root/$2"
  git -C "$dir" apply --reverse --check "$patch" 2>/dev/null && return
  git -C "$dir" apply "$patch"
  echo "fetch-vendor.sh: $1 patched with $2"
}

fetch_sparse() { # <directory under .upstream> <url> <commit> <directories of the repository to keep, blank separated>
  local dir="$root/.upstream/$1"
  [ -d "$dir" ] && return
  git init -q "$dir"
  git -C "$dir" sparse-checkout set $4
  git -C "$dir" fetch -q --depth 1 --filter=blob:none "$2" "$3"
  git -C "$dir" -c advice.detachedHead=false checkout -q FETCH_HEAD
  echo "fetch-vendor.sh: $1 at $3 ($4 only)"
}

fetch_file() { # <path under .upstream> <url> <sha-256>
  local file="$root/.upstream/$1"
  [ -f "$file" ] && return
  mkdir -p "$(dirname "$file")"
  curl -sSfL -o "$file.part" "$2"
  echo "$3  $file.part" | shasum -a 256 -c --status || { rm -f "$file.part"; echo "fetch-vendor.sh: $1 does not have the sha-256 $3" >&2; exit 1; }
  mv "$file.part" "$file"
  echo "fetch-vendor.sh: $1 ($2)"
}

fetch hesai_lidar/src/driver/HesaiLidar_SDK_2.0 \
  https://github.com/HesaiTechnology/HesaiLidar_SDK_2.0.git 357ff14c0b4486d21ac0de0b218e34546276cacb
# macOS: no <endian.h> and no termios2 (ports/hesai_lidar/UPSTREAM.md); the patch adds __APPLE__ branches only.
patch_tree hesai_lidar/src/driver/HesaiLidar_SDK_2.0 ports/hesai_lidar/macos.patch
fetch livox_hap/Livox-SDK2 \
  https://github.com/Livox-SDK/Livox-SDK2.git c0796f04c143143899c87a773d9f6b7136453c0b
# macOS: no bind to the broadcast address, and BSD's SO_REUSEPORT (ports/livox_hap/UPSTREAM.md); __APPLE__ branches only.
patch_tree livox_hap/Livox-SDK2 ports/livox_hap/macos.patch
fetch_sparse ur5e_demo/mujoco_menagerie \
  https://github.com/google-deepmind/mujoco_menagerie.git 79a68d43c43bf2a2b281495be4c0fe7759506db2 \
  universal_robots_ur5e
# Autoware: the packages are copied from here into their ports, byte for byte, edits marked (UPSTREAM.md of each).
fetch autoware_core \
  https://github.com/autowarefoundation/autoware_core.git 384bcd47e6d2fd21e5954a915153aa5303b34a53
fetch autoware_utils \
  https://github.com/autowarefoundation/autoware_utils.git 9cb6f102ab4fce01a1ba1b847c9a57e822184268
fetch point_cloud_msg_wrapper \
  https://gitlab.com/ApexAI/point_cloud_msg_wrapper.git 0a62affd736fc39744467ff3a68d7e1f6c3d1bb5
# Only the packages of the Autoware stack that the ports are taken from (the repository is large).
fetch_sparse autoware_universe \
  https://github.com/autowarefoundation/autoware_universe.git 62a5739d4d5a34f27f6aa15702c8ff59fa4d862c \
  "sensing/autoware_pointcloud_preprocessor perception/autoware_euclidean_cluster perception/autoware_shape_estimation perception/autoware_detected_object_feature_remover perception/autoware_multi_object_tracker perception/autoware_probabilistic_occupancy_grid_map sensing/autoware_image_transport_decompressor localization"
# gnss_poser: the messages of the Autoware stack, the projection of its map (Lanelet2 and the extension of Autoware).
fetch_sparse autoware_msgs \
  https://github.com/autowarefoundation/autoware_msgs.git bb8e7bf5d97168663e0e7b357929e4fcdbd3a967 \
  "autoware_map_msgs autoware_sensing_msgs autoware_perception_msgs"
fetch_sparse autoware_internal_msgs \
  https://github.com/autowarefoundation/autoware_internal_msgs.git 4144effa727d194554ad78d343683201bbbbc427 \
  autoware_internal_debug_msgs
fetch_sparse Lanelet2 \
  https://github.com/fzi-forschungszentrum-informatik/Lanelet2.git 1d88ad28baa5b6962d80642422c0667ae88bfdae \
  "lanelet2_core lanelet2_io lanelet2_projection"
fetch autoware_lanelet2_extension \
  https://github.com/autowarefoundation/autoware_lanelet2_extension.git b1df9ed04d361562b08b1a0ac33451c2031b8f8c
fetch_sparse geographic_info \
  https://github.com/ros-geographic-info/geographic_info.git 6ad4ef3fcdc7cfbb50689a873cb9607758f601a4 \
  geographic_msgs
# euclidean_cluster: its messages (DetectedObjectsWithFeature of tier4_perception_msgs).
fetch_sparse tier4_autoware_msgs \
  https://github.com/tier4/tier4_autoware_msgs.git ed0b9e86ff72598178c9030ec1b52515ef98d69a \
  tier4_perception_msgs
# multi_object_tracker: its assignment solver (the version Autoware's autoware_core pins) and the identifier of a track (ROS jazzy).
fetch muSSP \
  https://github.com/tier4/muSSP.git c79e98fd5e658f4f90c06d93472faa977bc873b9
fetch_sparse unique_identifier_msgs \
  https://github.com/ros2/unique_identifier_msgs.git 901599ee92c2ee949f42a5c5d821c92b3e515d69 \
  msg
# The weights of the YOLOX detector (autoware_yolox): the official COCO yolox_tiny.onnx of the YOLOX repository (Apache 2.0, Megvii),
# 20 MB, not committed. The directory is the port's name: the container build stages it with the port.
fetch_file autoware_yolox/yolox_tiny.onnx \
  https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_tiny.onnx \
  427cc366d34e27ff7a03e2899b5e3671425c262ea2291f88bb942bc1cc70b0f7
# The image pipeline of the cameras: rectify and resize of image_proc (jazzy).
fetch_sparse image_pipeline \
  https://github.com/ros-perception/image_pipeline.git 6c3df3099bc7b1ec92215719215c8eefd0d3aa69 \
  image_proc
# image_proc's rectification is image_geometry's pinhole camera model (vision_opencv, jazzy).
fetch_sparse vision_opencv \
  https://github.com/ros-perception/vision_opencv.git 49ed4e5e5104f9d53cddec68c87e8f5c8983a361 \
  image_geometry
# The weights of the YOLOX detector (autoware_yolox): the official COCO yolox_tiny.onnx of the YOLOX repository (Apache 2.0, Megvii),
# 20 MB, not committed. The directory is the port's name: the container build stages it with the port.
fetch_file autoware_yolox/yolox_tiny.onnx \
  https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_tiny.onnx \
  427cc366d34e27ff7a03e2899b5e3671425c262ea2291f88bb942bc1cc70b0f7
# Localization of the Isuzu bags: the Applanix driver (its conversion of the GSOF INS solution).
fetch applanix \
  https://github.com/autowarefoundation/applanix.git 6689c1ba2796b2c6cc77a6e9c5dd1c1507d8f862
