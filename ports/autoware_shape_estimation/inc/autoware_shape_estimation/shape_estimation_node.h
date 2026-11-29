#pragma once

/// @file
/// ShapeEstimationNode: the shape estimation of Autoware (autoware_shape_estimation, rule-based) as a triggered cycle. For each
/// cluster of `input` (DetectedObjectsWithFeature, as the clustering sends them) it fits the shape that its label asks for (a bounding
/// box, a cylinder or a convex hull of the points, corrected and filtered for a vehicle) and sends the objects with that shape and
/// the pose of the shape on `objects`. The model of TensorRT (`use_ml_shape_estimator`) is not here.
/// - input: Arrivals, a trigger; objects: the same type, the objects with shape and pose; a cluster that cannot be fitted is sent as
///   UNKNOWN with its centroid (`fix_filtered_objects_label_to_unknown`) or dropped. Sent only while somebody reads it (upstream).
/// - debug_cyclic_time_ms, debug_processing_time_ms: upstream's debug publisher.
/// - diagnostics: the status of the node, 1 time a second.

#include <hypha/diagnostic_updater.h>
#include <hypha/hypha.h>

#include <autoware_internal_debug_msgs/Float64Stamped.h>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <tier4_perception_msgs/DetectedObjectsWithFeature.h>

#include "autoware/shape_estimation/shape_estimator.hpp"

#include <autoware_utils_system/stop_watch.hpp>

#include <chrono>
#include <cstdint>
#include <memory>

namespace autoware_shape_estimation {

namespace policies {

// The service policy of the objects: the one of the clustering's output, which is the same type (a topic refuses a port that names
// another policy).
inline constexpr hypha::Qos objects{.name = "cluster_objects", .publishers = 1, .subscribers = 2, .maxDepth = 3};

}  // namespace policies

class ShapeEstimationNode final : public hypha::CycleNode
{
  public:
    using Objects = tier4_perception_msgs::DetectedObjectsWithFeature;
    using Float64Stamped = autoware_internal_debug_msgs::Float64Stamped;

    Arrivals<Objects> input{
        *this, "input", policies::objects,
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3)))};
    Output<Objects> objects{
        *this, "objects", policies::objects,
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3))),
        maxPayloadDynamic(hypha::config().required<uint64_t>("output_max_bytes", hypha::constraints::range(1, 1 << 30)))};
    Output<Float64Stamped>                   debug_cyclic_time_ms{*this, "debug_cyclic_time_ms", optionalTopic, perStep(3)};
    Output<Float64Stamped>                   debug_processing_time_ms{*this, "debug_processing_time_ms", optionalTopic, perStep(3)};
    Output<diagnostic_msgs::DiagnosticArray> diagnostics{*this, "diagnostics"};

    /// Reads the parameters. @throws hypha::ConfigError for a value that is out of range or missing.
    ShapeEstimationNode();

    void setup(hypha::Node&) override;
    void step(const hypha::CycleTime& time) override;

    uint64_t objectsEstimated() const { return estimated_; }
    uint64_t objectsFailed() const { return failed_; }

  private:
    void callback(const Objects& input_msg, const hypha::CycleTime& time);
    void statusDiagnostics(hypha::DiagnosticStatusWrapper& status);

    bool                                                        use_vehicle_reference_yaw_;
    bool                                                        use_vehicle_reference_shape_size_;
    bool                                                        fix_filtered_objects_label_to_unknown_;
    std::unique_ptr<autoware::shape_estimation::ShapeEstimator> estimator_;
    hypha::DiagnosticUpdater                                    diagnostic_updater_;
    autoware_utils_system::StopWatch<std::chrono::milliseconds> stop_watch_;
    uint64_t                                                    estimated_{0};
    uint64_t                                                    failed_{0};
};

}  // namespace autoware_shape_estimation
