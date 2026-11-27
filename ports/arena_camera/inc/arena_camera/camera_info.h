#pragma once

// The CameraInfo of the camera: the one that setupInitialCameraInfo of arena_camera_ros makes
// for a camera nobody calibrated, and the calibration that a parameter file may hold in place of
// the camera_info_url of the ROS node.

#include <sensor_msgs/CameraInfo.h>

#include <cstdint>
#include <optional>
#include <string>

namespace arena_camera {

/// The CameraInfo of a camera with no calibration (REP 104): the size of its window, no
/// distortion model and every matrix zero.
sensor_msgs::CameraInfo uncalibratedCameraInfo(const std::string& frame_id, uint32_t width, uint32_t height);

/// The calibration of the [calibration] table, which has the fields of the camera info file of
/// ROS (image_width, image_height, camera_name, distortion_model, and the matrices
/// camera_matrix, distortion_coefficients, rectification_matrix, projection_matrix, each with
/// rows, cols and data); no frame_id is set.
/// @return Nothing when the file has no such table.
/// @throws hypha::ParameterError for a matrix of the wrong size.
std::optional<sensor_msgs::CameraInfo> readCalibration();

}  // namespace arena_camera
