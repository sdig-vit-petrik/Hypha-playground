#include "image_proc/resize.hpp"

#include <opencv2/imgproc.hpp>

namespace image_proc {

cv::Size resizedSize(const ResizeParameters& parameters, int input_rows, int input_cols)
{
    if (parameters.use_scale) {
        // cv::resize of dsize (0, 0): the size of the scale, rounded as OpenCV rounds it
        return cv::Size(
            cv::saturate_cast<int>(input_cols * parameters.scale_width), cv::saturate_cast<int>(input_rows * parameters.scale_height));
    }
    const int height = parameters.height == -1 ? input_rows : parameters.height;
    const int width = parameters.width == -1 ? input_cols : parameters.width;
    return cv::Size(width, height);
}

// The lines of ResizeNode::imageCb (image_proc/src/resize.cpp, image_pipeline jazzy) from the resize on, in the
// same order; the messages are not here, the matrices are (UPSTREAM.md, edit 3).
sensor_msgs::msg::CameraInfo resize(
    const ResizeParameters& parameters, const cv::Mat& image, const sensor_msgs::msg::CameraInfo& info, cv::Mat& scaled)
{
    const bool use_scale_ = parameters.use_scale;
    const double scale_width_ = parameters.scale_width;
    const double scale_height_ = parameters.scale_height;
    const int width_ = parameters.width;
    const int height_ = parameters.height;

    if (use_scale_) {
        cv::resize(image, scaled, cv::Size(0, 0), scale_width_, scale_height_, parameters.interpolation);
    } else {
        int height = height_ == -1 ? image.rows : height_;
        int width = width_ == -1 ? image.cols : width_;
        cv::resize(image, scaled, cv::Size(width, height), 0, 0, parameters.interpolation);
    }

    sensor_msgs::msg::CameraInfo dst_info = info;
    sensor_msgs::msg::CameraInfo* dst_info_msg = &dst_info;
    const sensor_msgs::msg::CameraInfo* info_msg = &info;

    double scale_y;
    double scale_x;

    if (use_scale_) {
        scale_y = scale_height_;
        scale_x = scale_width_;
        dst_info_msg->height = static_cast<int>(info_msg->height * scale_height_);
        dst_info_msg->width = static_cast<int>(info_msg->width * scale_width_);
    } else {
        scale_y = static_cast<double>(height_) / info_msg->height;
        scale_x = static_cast<double>(width_) / info_msg->width;
        dst_info_msg->height = height_;
        dst_info_msg->width = width_;
    }

    dst_info_msg->K[0] = dst_info_msg->K[0] * scale_x;  // fx
    dst_info_msg->K[2] = dst_info_msg->K[2] * scale_x;  // cx
    dst_info_msg->K[4] = dst_info_msg->K[4] * scale_y;  // fy
    dst_info_msg->K[5] = dst_info_msg->K[5] * scale_y;  // cy

    dst_info_msg->P[0] = dst_info_msg->P[0] * scale_x;  // fx
    dst_info_msg->P[2] = dst_info_msg->P[2] * scale_x;  // cx
    dst_info_msg->P[3] = dst_info_msg->P[3] * scale_x;  // T
    dst_info_msg->P[5] = dst_info_msg->P[5] * scale_y;  // fy
    dst_info_msg->P[6] = dst_info_msg->P[6] * scale_y;  // cy

    dst_info_msg->roi.x_offset = static_cast<int>(dst_info_msg->roi.x_offset * scale_x);
    dst_info_msg->roi.y_offset = static_cast<int>(dst_info_msg->roi.y_offset * scale_y);
    dst_info_msg->roi.width = static_cast<int>(dst_info_msg->roi.width * scale_x);
    dst_info_msg->roi.height = static_cast<int>(dst_info_msg->roi.height * scale_y);

    return dst_info;
}

}  // namespace image_proc
