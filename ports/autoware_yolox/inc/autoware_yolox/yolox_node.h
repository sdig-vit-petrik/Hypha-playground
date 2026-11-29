#pragma once

/// @file
/// YoloXNode: the node of autoware_tensorrt_yolox as a triggered cycle on the CPU. Every image of `image` is run through the
/// detector and its objects are sent on `objects` as the ROIs of Autoware's DetectedObjectsWithFeature, with the header of the image:
/// the box of each as the roi of its feature, the score as its existence probability, the class (through the remap of the labels) as
/// its classification with probability 1. A class that the remap does not map is dropped. An image the node cannot read (an encoding
/// other than bgr8 and rgb8) is logged and nothing is sent.
/// - image: Arrivals, a trigger; each image is read where it arrived (a view).
/// - objects: the detections, an empty list for an image with none.

#include <hypha/hypha.h>
#include <hypha/qos.h>

#include "autoware_yolox/yolox_detector.h"

#include <sensor_msgs/Image.h>
#include <tier4_perception_msgs/DetectedObjectsWithFeature.h>

// The service policy of the objects with a feature of the stack: the clusters, the ROIs and the fused clusters are this one type, and a topic
// refuses a port that names another policy than the node that made it (the name and the limits are those of the cluster node's own: its
// qos.h, the shape estimation's and the feature remover's).
template <>
struct hypha::QosOf<tier4_perception_msgs::DetectedObjectsWithFeature>
{
    static constexpr hypha::Qos value{.name = "cluster_objects", .publishers = 1, .subscribers = 2, .maxDepth = 3};
};

namespace autoware_yolox {

class YoloXNode final : public hypha::CycleNode
{
  public:
    using Image = sensor_msgs::Image;
    using Objects = tier4_perception_msgs::DetectedObjectsWithFeature;

    Arrivals<hypha::View<Image>> image{
        *this, "image", hypha::imageQos,
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 2)))};
    // one output for each image of a step: the bound of the queue
    Output<Objects> objects{
        *this, "objects",
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 2))),
        maxPayloadDynamic(hypha::config().required<uint64_t>(
            "output_max_bytes", hypha::constraints::range(1, 1 << 30)))};

    /// Reads the parameters and the label files, and loads the model; a refusal stops the start with exit 78.
    YoloXNode();

    void setup(hypha::Node&) override;
    void step(const hypha::CycleTime& time) override;

  private:
    void onImage(const hypha::ViewPtr<Image>& image_msg);

    Detector detector_;
};

}  // namespace autoware_yolox
