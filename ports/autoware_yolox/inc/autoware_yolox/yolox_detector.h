#pragma once

/// @file
/// The detector of autoware_tensorrt_yolox on the CPU: the network is run by OpenCV's dnn module (ONNX), the letterbox is OpenCV's
/// resize, and the decoding of its raw output is upstream's (YoloXDecoder). Upstream's TensorRT engine, its GPU kernel and its
/// multi-task head (segmentation masks) are not here: UPSTREAM.md.

#include "autoware/tensorrt_yolox/label.hpp"
#include "autoware/tensorrt_yolox/yolox_decoder.hpp"

#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>

#include <string>
#include <vector>

namespace autoware_yolox {

struct DetectorConfig
{
    std::string model_path;
    /// The size of the input of the network (416 x 416 for YOLOX-tiny).
    int input_width = 416;
    int input_height = 416;
    float score_threshold = 0.35F;
    float nms_threshold = 0.7F;
    /// The classes of the network, indexed by its output class: the name, and the class of Autoware it is sent as (unmapped: dropped).
    std::vector<autoware::tensorrt_yolox::RoiLabel> roi_labels;
};

class Detector
{
  public:
    /// @throws std::runtime_error when the model cannot be read.
    explicit Detector(DetectorConfig config);

    /// The objects found in a BGR image of 8 bits: their boxes in its pixels, the class of the network and its score, strongest first.
    autoware::tensorrt_yolox::ObjectArray detect(const cv::Mat& bgr);

    /// The label of a class of the network (its name, and the class of Autoware it is sent as).
    const autoware::tensorrt_yolox::RoiLabel& label(int type) const { return this->config_.roi_labels.at(static_cast<size_t>(type)); }

  private:
    DetectorConfig config_;
    cv::dnn::Net net_;
    autoware::tensorrt_yolox::YoloXDecoder decoder_;
};

}  // namespace autoware_yolox
