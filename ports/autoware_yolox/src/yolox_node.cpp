#include <hypha/hypha.h>
#include <hypha/companions/node_state.h>

HYPHA_LOG_MODULE_INIT("yolox")

#include "autoware_yolox/yolox_node.h"

#include <opencv2/imgproc.hpp>

#include <sensor_msgs/image_encodings.h>

#include <algorithm>
#include <exception>
#include <stdexcept>
#include <utility>
#include <string>

namespace autoware_yolox {

namespace {

/// The parameters of upstream's node, with its names (`model_path`, `score_threshold`, `nms_threshold`, `label_path`, `roi_remap_path`)
/// and the two sizes that its engine tells.
DetectorConfig readConfig()
{
    namespace constraints = hypha::constraints;
    DetectorConfig config;
    config.model_path = hypha::config().required<std::string>("model_path");
    config.input_width = hypha::config().required<int>("input_width", constraints::range(32, 4096));
    config.input_height = hypha::config().required<int>("input_height", constraints::range(32, 4096));
    config.score_threshold = static_cast<float>(hypha::config().required<double>("score_threshold", constraints::range(0.0, 1.0)));
    config.nms_threshold = static_cast<float>(hypha::config().required<double>("nms_threshold", constraints::range(0.0, 1.0)));
    try {
        config.roi_labels = autoware::tensorrt_yolox::load_label_maps(
            hypha::config().required<std::string>("label_path"), hypha::config().required<std::string>("roi_remap_path"), "");
    } catch (const std::exception& e) {
        throw hypha::ConfigError(std::string("hypha: yolox: ") + e.what());
    }
    return config;
}

/// The detector of the configuration; a model that cannot be read is a refused configuration as well.
Detector makeDetector()
{
    DetectorConfig config = readConfig();
    try {
        return Detector(std::move(config));
    } catch (const std::runtime_error& e) {
        throw hypha::ConfigError(std::string("hypha: yolox: ") + e.what());
    }
}

}  // namespace

YoloXNode::YoloXNode() : detector_(makeDetector()) {}

void YoloXNode::setup(hypha::Node&)
{
    this->setTrigger(this->image);
}

hypha::State YoloXNode::step(const hypha::CycleTime&)
{
    for (const hypha::ViewPtr<Image>& image_msg : this->image.samples()) {
        this->onImage(image_msg);
    }
    return hypha::companions::stateOf(this->image, "image");
}

void YoloXNode::onImage(const hypha::ViewPtr<Image>& image_msg)
{
    namespace enc = sensor_msgs::image_encodings;
    try {
        const bool rgb = image_msg->encoding == enc::RGB8;
        if (!rgb && image_msg->encoding != enc::BGR8) {
            HYPHA_LOG_ERROR("[on_image] the encoding '{}' is neither bgr8 nor rgb8: the image is dropped", image_msg->encoding);
            return;
        }
        const cv::Mat view(
            static_cast<int>(image_msg->height), static_cast<int>(image_msg->width), CV_8UC3,
            const_cast<uint8_t*>(image_msg->data.data()), image_msg->step);
        cv::Mat bgr;
        if (rgb) {
            cv::cvtColor(view, bgr, cv::COLOR_RGB2BGR);
        } else {
            bgr = view;
        }

        Objects out;
        out.header = image_msg->header;
        for (const autoware::tensorrt_yolox::Object& yolox_object : this->detector_.detect(bgr)) {
            tier4_perception_msgs::DetectedObjectWithFeature object;
            object.feature.roi.x_offset = yolox_object.x_offset;
            object.feature.roi.y_offset = yolox_object.y_offset;
            object.feature.roi.width = yolox_object.width;
            object.feature.roi.height = yolox_object.height;
            object.object.existence_probability = yolox_object.score;

            // direct mapping from YOLOX ID to class ID
            const int target_class_id = this->detector_.label(yolox_object.type).class_id;

            // drop the object if it is marked as ignore
            if (target_class_id == autoware::tensorrt_yolox::g_unmapped_label_id) {
                continue;
            }

            autoware_perception_msgs::ObjectClassification classification;
            classification.label = static_cast<uint8_t>(target_class_id);
            classification.probability = 1.0F;
            object.object.classification.push_back(classification);

            out.feature_objects.push_back(object);
        }
        this->objects.send(out);
    } catch (const std::exception& e) {
        HYPHA_LOG_ERROR("[on_image] {}", e.what());
    }
}

}  // namespace autoware_yolox
