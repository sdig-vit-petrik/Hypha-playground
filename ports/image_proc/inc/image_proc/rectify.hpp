#pragma once

/// @file
/// The rectification of image_proc's RectifyNode, without the node: the body of its `imageCb` once the
/// image and its camera info are in hand.

#include <image_geometry/pinhole_camera_model.hpp>

#include <opencv2/core.hpp>

#include <sensor_msgs/msg/camera_info.hpp>

namespace image_proc {

enum class RectifyResult
{
    /// `k[0]` of the camera info is 0: the camera is not calibrated, nothing to send (upstream logs an error).
    Uncalibrated,
    /// No distortion: upstream sends the input message as it is; the output is not written.
    PassedAlong,
    /// The rectified image is written to the output.
    Rectified,
};

class Rectifier
{
public:
    /// @param interpolation the OpenCV interpolation flag (upstream's `interpolation`, 1 = linear).
    explicit Rectifier(int interpolation) : interpolation_(interpolation) {}

    /// Rectifies @p image with the calibration of @p info into @p rect. @p rect of the size and type of
    /// the image is written where it is (a matrix over the loan of an output); another one is reallocated.
    RectifyResult rectify(const sensor_msgs::msg::CameraInfo& info, const cv::Mat& image, cv::Mat& rect);

private:
    int interpolation_;
    image_geometry::PinholeCameraModel model_;
};

}  // namespace image_proc
