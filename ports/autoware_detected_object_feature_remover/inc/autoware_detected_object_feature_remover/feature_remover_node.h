#pragma once

/// @file
/// DetectedObjectFeatureRemoverNode: autoware_detected_object_feature_remover as a triggered cycle. Each message of `input`
/// (DetectedObjectsWithFeature: the objects with the points of their clusters) is sent as DetectedObjects on `output`: the objects, without
/// their features; with `run_convex_hull_conversion` each object's shape is the convex hull of its cluster (a POLYGON at the pose of
/// its centroid), as upstream's `convertToDetectedObjects` does.

#include <hypha/hypha.h>

#include <autoware_perception_msgs/DetectedObjects.h>
#include <tier4_perception_msgs/DetectedObjectsWithFeature.h>

#include "autoware/detected_object_feature_remover/convert.hpp"

#include <cstdint>

namespace autoware_detected_object_feature_remover {

namespace policies {

// The service policy of the objects with features: the one of the clustering's and the shape estimation's output, which is the same
// type (a topic refuses a port that names another policy).
inline constexpr hypha::Qos objects_with_feature{.name = "cluster_objects", .publishers = 1, .subscribers = 2, .maxDepth = 3};

}  // namespace policies

class DetectedObjectFeatureRemoverNode final : public hypha::CycleNode
{
  public:
    using ObjectsWithFeature = tier4_perception_msgs::DetectedObjectsWithFeature;
    using Objects = autoware_perception_msgs::DetectedObjects;

    Arrivals<ObjectsWithFeature> input{
        *this, "input", policies::objects_with_feature,
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3)))};
    Output<Objects> output{
        *this, "output",
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3))),
        maxPayloadDynamic(hypha::config().required<uint64_t>("output_max_bytes", hypha::constraints::range(1, 1 << 30)))};

    /// Reads the parameters. @throws hypha::ConfigError for a value that is out of range or missing.
    DetectedObjectFeatureRemoverNode();

    void setup(hypha::Node&) override;
    void step(const hypha::CycleTime& time) override;

  private:
    autoware::detected_object_feature_remover::convert::ConvertParams convert_params_;
};

}  // namespace autoware_detected_object_feature_remover
