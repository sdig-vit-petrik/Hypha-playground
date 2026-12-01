#include "autoware_yolox/yolox_detector.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace autoware_yolox {

Detector::Detector(DetectorConfig config)
    : config_(std::move(config)),
      decoder_(
          static_cast<int>(config_.roi_labels.size()), config_.input_width, config_.input_height, config_.score_threshold,
          config_.nms_threshold)
{
    try {
        this->net_ = cv::dnn::readNetFromONNX(this->config_.model_path);
    } catch (const cv::Exception& e) {
        throw std::runtime_error("the YOLOX model '" + this->config_.model_path + "' cannot be read: " + e.what());
    }
    if (this->net_.empty()) {
        throw std::runtime_error("the YOLOX model '" + this->config_.model_path + "' is empty (run scripts/fetch-vendor.sh)");
    }
}

autoware::tensorrt_yolox::ObjectArray Detector::detect(const cv::Mat& bgr)
{
    // The letterbox of upstream's kernel (resize_bilinear_letterbox_nhwc_to_nchw32_batch_gpu): the image is scaled to fit the input
    // with its aspect ratio, bilinear, at its top left, and the rest of the input is 114. The values stay 0 to 255, BGR (norm_factor 1.0).
    const float scale =
        std::min(static_cast<float>(this->config_.input_width) / bgr.cols, static_cast<float>(this->config_.input_height) / bgr.rows);
    cv::Mat input(this->config_.input_height, this->config_.input_width, CV_8UC3, cv::Scalar(114, 114, 114));
    cv::Mat resized;
    cv::resize(bgr, resized, cv::Size(), scale, scale, cv::INTER_LINEAR);
    resized.copyTo(input(cv::Rect(0, 0, std::min(resized.cols, input.cols), std::min(resized.rows, input.rows))));

    this->net_.setInput(cv::dnn::blobFromImage(input, 1.0, cv::Size(), cv::Scalar(), /*swapRB=*/false, /*crop=*/false));
    const cv::Mat output = this->net_.forward();

    autoware::tensorrt_yolox::ObjectArray objects;
    cv::Size size = bgr.size();
    this->decoder_.decodeOutputs(const_cast<float*>(output.ptr<float>()), objects, scale, size);
    return objects;
}

}  // namespace autoware_yolox
