#pragma once

/// @file
/// The resizing of image_proc's ResizeNode, without the node: the body of its `imageCb`.

#include <opencv2/core.hpp>

#include <sensor_msgs/msg/camera_info.hpp>

namespace image_proc {

/// The parameters of ResizeNode, as it declares them.
struct ResizeParameters
{
    int interpolation = 1;
    bool use_scale = true;
    double scale_height = 1.0;
    double scale_width = 1.0;
    int height = -1;
    int width = -1;
};

/// The size of the resized image of an input of @p input_rows x @p input_cols (as `cv::resize` takes it).
cv::Size resizedSize(const ResizeParameters& parameters, int input_rows, int input_cols);

/// Resizes @p image into @p scaled (written where it is when it has the size and type of the result: a matrix
/// over the loan of an output), and returns the camera info of the result, which `info` scaled with it.
sensor_msgs::msg::CameraInfo resize(
    const ResizeParameters& parameters, const cv::Mat& image, const sensor_msgs::msg::CameraInfo& info, cv::Mat& scaled);

}  // namespace image_proc
