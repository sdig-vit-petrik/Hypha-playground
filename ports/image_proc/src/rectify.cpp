#include "image_proc/rectify.hpp"

namespace image_proc {

// The lines of RectifyNode::imageCb (image_proc/src/rectify.cpp, image_pipeline jazzy) from the check of
// the calibration on, in the same order; the messages are not here, the matrices are (UPSTREAM.md, edit 3).
RectifyResult Rectifier::rectify(const sensor_msgs::msg::CameraInfo& info, const cv::Mat& image, cv::Mat& rect)
{
    // Verify camera is actually calibrated
    if (info.K[0] == 0.0) {
        return RectifyResult::Uncalibrated;
    }

    // If zero distortion, just pass the message along
    bool zero_distortion = true;

    for (size_t i = 0; i < info.D.size(); ++i) {
        if (info.D[i] != 0.0) {
            zero_distortion = false;
            break;
        }
    }

    // This will be true if D is empty/zero sized
    if (zero_distortion) {
        return RectifyResult::PassedAlong;
    }

    // Update the camera model
    this->model_.fromCameraInfo(info);

    // Rectify
    this->model_.rectifyImage(image, rect, this->interpolation_);
    return RectifyResult::Rectified;
}

}  // namespace image_proc
