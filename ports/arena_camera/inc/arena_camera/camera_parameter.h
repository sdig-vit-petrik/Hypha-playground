#pragma once

// The parameters of arena_camera_node, read from the parameter file once, at start. They are
// the ROS parameters of ArenaCameraParameter (arena_camera_parameter.cpp) that the node uses.

#include <chrono>
#include <cstddef>
#include <optional>
#include <string>

namespace arena_camera {

struct CameraParameter
{
    std::string camera_frame;
    // The DeviceUserID of the camera to open, or its tail; empty opens the camera found first.
    std::string device_user_id;
    // Frames a second; -1 asks for the fastest the camera does. The device may lower it.
    double      frame_rate;
    // A ROS encoding the camera is asked for; empty keeps the camera's pixel format.
    std::string image_encoding;
    std::optional<size_t> binning_x, binning_y;
    // Exposure time in microseconds, gain as a part of the camera's range, gamma.
    std::optional<double> exposure, gain, gamma;
    // An exposure or a gain that is given fixes the value: its auto mode is off.
    bool exposure_auto, gain_auto;
    // How long one image is waited for before the grab counts as failed.
    std::chrono::milliseconds grab_timeout;
    // How long the service set_brightness searches (exposure_search_timeout of upstream, 5 s).
    std::chrono::duration<double> exposure_search_timeout;
};

/// Reads and checks the parameters.
/// @throws hypha::ParameterError for a value out of its range.
CameraParameter readCameraParameter();

}  // namespace arena_camera
