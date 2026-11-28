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

/// The calibration file that camera_info_url of the parameter file names, read by
/// hypha::readCameraInfo (the YAML of camera_calibration, as the camera_info_manager of ROS read
/// it); no frame_id is set.
struct Calibration
{
    sensor_msgs::CameraInfo info;
    std::string             camera_name;
};

/// The file named by camera_info_url, which is a path (a name relative to the directory of the
/// parameter file) in place of the URL of ROS. Empty when the parameter file has no such key.
std::string cameraInfoPath();

/// @return Nothing when there is no camera_info_url, or no file of that name yet.
/// @throws hypha::ConfigError for a file that cannot be read or is no calibration.
std::optional<Calibration> readCalibration();

/// Writes @p info as camera_calibration does, to @p path, through a file beside it, so that a
/// reader never sees half of it; readCameraInfo reads it back.
/// @return Why it could not, or an empty string.
std::string writeCameraInfo(const std::string& path, const sensor_msgs::CameraInfo& info, const std::string& camera_name);

}  // namespace arena_camera
