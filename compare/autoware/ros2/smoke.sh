#!/usr/bin/env bash
# The image of the ROS 2 side holds what the comparison runs: every package has its executables, the perception components are
# registered, and the two adapters are there. Exit 1 if one is missing.
#   docker run --rm <image> /repo/compare/autoware/ros2/smoke.sh      (with the repository mounted at /repo)
setup="${AUTOWARE_SETUP:-/opt/autoware/install/setup.bash}"
# shellcheck disable=SC1090
source /opt/ros/humble/setup.bash
[ -f "$setup" ] && source "$setup"
set -u

packages="autoware_crop_box_filter autoware_ground_filter autoware_euclidean_cluster autoware_shape_estimation
autoware_detected_object_feature_remover autoware_multi_object_tracker autoware_map_projection_loader autoware_gnss_poser
autoware_gyro_odometer autoware_ekf_localizer compare_adapters"
components="autoware::crop_box_filter::CropBoxFilterNode
autoware::ground_filter::GroundFilterComponent
autoware::euclidean_cluster::EuclideanClusterNode
autoware::euclidean_cluster::VoxelGridBasedEuclideanClusterNode
autoware::shape_estimation::ShapeEstimationNode
autoware::detected_object_feature_remover::DetectedObjectFeatureRemover
autoware::multi_object_tracker::MultiObjectTracker
compare_adapters::LvxReplayNode
compare_adapters::IsuzuInitializerNode"
executables="compare_adapters:lvx_replay_node compare_adapters:isuzu_initializer_node"

missing=0
for package in $packages; do
  if ros2 pkg executables "$package" 2>/dev/null | grep -q "^$package "; then
    echo "ok       executables of $package"
  else
    echo "MISSING  executables of $package"; missing=1
  fi
done
for executable in $executables; do
  if ros2 pkg executables "${executable%%:*}" 2>/dev/null | grep -qx "${executable%%:*} ${executable##*:}"; then
    echo "ok       $executable"
  else
    echo "MISSING  $executable"; missing=1
  fi
done
types="$(ros2 component types 2>/dev/null)"
for component in $components; do
  if grep -qx "[[:space:]]*$component" <<<"$types"; then
    echo "ok       component $component"
  else
    echo "MISSING  component $component"; missing=1
  fi
done
exit "$missing"
