#pragma once

/// @file
/// MultiObjectTrackerNode: autoware_multi_object_tracker as a cycle. It follows the objects that its detection channels report: each
/// detection is brought into the world frame, associated with the tracks that exist, and the tracks are updated, created and pruned, as
/// upstream's node does. The tracks are sent with their ids, their pose, velocity and acceleration, and their shape.
/// - detection01, detection02, ...: Arrivals of DetectedObjects, one for each `[[input_channels]]` entry of the parameter file, in its order
///   (upstream's `input/detectionNN/objects` and `input/detectionNN/channel`, at most 12). A step takes in the detections that arrived, in
///   the order of their stamps, across the channels; a step is made by each of them, or by the rate of the publication when
///   `publish_on_timer` is set (upstream's publish timer, 10 times `publish_rate`).
/// - odometry: Arrivals of Odometry, a port of its own topic (optional: the file leaves it out with `ego_source = "tf"`). With
///   `ego_source = "odometry"` the ego pose is interpolated from them; with "tf" it is the transform of `ego_frame_id` in `world_frame_id`,
///   from `transforms`.
/// - objects: the tracks (TrackedObjects) in `world_frame_id`. merged_objects (DetectedObjects in `ego_frame_id`, with
///   `publish_merged_objects`) and tentative_objects (with `publish_tentative_objects`): upstream's optional outputs, ports with a topic
///   of the file when their parameter is set.
/// - diagnostics: the status of the timing of the pipeline (the delay of the detections, the extrapolation of the tracks), 10 times a second.

#include <hypha/companions/cycle_timer.h>
#include <hypha/diagnostic_updater.h>
#include <hypha/hypha.h>
#include <hypha/tf/transforms.h>

#include <autoware_perception_msgs/DetectedObjects.h>
#include <autoware_perception_msgs/TrackedObjects.h>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <nav_msgs/Odometry.h>

#include "multi_object_tracker_core.hpp"

#include <cstddef>
#include <memory>
#include <vector>

namespace autoware_multi_object_tracker {

namespace policies {

// The service policy of the tracks and of the optional outputs: the scene of a step is a message of up to `output_max_bytes`, so the shared
// memory of the pool is bounded by the depth: a few readers (a recorder, a bridge, the planner), eight steps' worth of publications.
inline constexpr hypha::Qos tracks{.name = "tracks", .publishers = 1, .subscribers = 4, .maxDepth = 8};

}  // namespace policies

class MultiObjectTrackerNode final : public hypha::CycleNode
{
  public:
    using Detections = autoware_perception_msgs::DetectedObjects;
    using Tracks = autoware_perception_msgs::TrackedObjects;

    /// The most channels upstream's node has (`input/detection01` to `input/detection12`).
    static constexpr size_t MAX_INPUT_CHANNELS = 12;
    /// The detections of a channel that a step takes in, and the tracks that a step may send (a publication for each detection of the
    /// channel that triggers it, and the publication of the timer).
    static constexpr uint32_t DETECTIONS_PER_STEP = 4;
    static constexpr uint32_t PUBLICATIONS_PER_STEP = DETECTIONS_PER_STEP + 1;

    // The dynamic transforms come from `tf_topic` (default /tf), as in the other ports of the stack (the crop box's UPSTREAM.md).
    hypha::Transforms transforms{
        *this, hypha::tf::DEFAULT_CACHE,
        hypha::TransformTopics{.tf = hypha::config().optional<std::string>("tf_topic", std::string("/tf"))}};

    Output<Tracks> objects{
        *this, "objects", policies::tracks, perStep(PUBLICATIONS_PER_STEP),
        maxPayloadDynamic(hypha::config().required<uint64_t>("output_max_bytes", hypha::constraints::range(1, 1 << 30)))};
    Output<diagnostic_msgs::DiagnosticArray> diagnostics{*this, "diagnostics"};
    // upstream's optional ports: the file gives them a topic with the parameter that asks for them
    Arrivals<nav_msgs::Odometry> odometry{*this, "odometry", optionalTopic, perStep(32)};
    Output<Detections>           merged_objects{
        *this, "merged_objects", policies::tracks, optionalTopic, perStep(PUBLICATIONS_PER_STEP),
        maxPayloadDynamic(hypha::config().required<uint64_t>("output_max_bytes", hypha::constraints::range(1, 1 << 30)))};
    Output<Tracks> tentative_objects{
        *this, "tentative_objects", policies::tracks, optionalTopic, perStep(PUBLICATIONS_PER_STEP),
        maxPayloadDynamic(hypha::config().required<uint64_t>("output_max_bytes", hypha::constraints::range(1, 1 << 30)))};

    /// Reads the parameters. @throws hypha::ConfigError for a value that is out of range or missing, or an inconsistent configuration.
    MultiObjectTrackerNode();

    void setup(hypha::Node&) override;
    void step(const hypha::CycleTime& time) override;

    /// The input port of the channel `index` (`detection01` is 0), for a test that delivers to it.
    Arrivals<Detections>& detectionPort(size_t index)
    {
        return *detections_.at(index);
    }
    /// The parameters as read (upstream's `params_`).
    const autoware::multi_object_tracker::MultiObjectTrackerParameters& parameters() const
    {
        return params_;
    }

  private:
    static autoware::multi_object_tracker::MultiObjectTrackerParameters readParameters();
    static autoware::multi_object_tracker::TrackerDebugger::Settings readDebugSettings();

    void onMeasurement(size_t channel, const Detections& message);
    void processObjects();
    void publish();
    void publishOptional(const rclcpp::Time& object_time, size_t tracked_objects_size);
    void diagnoseTiming(hypha::DiagnosticStatusWrapper& status);

    autoware::multi_object_tracker::MultiObjectTrackerParameters params_;
    autoware::multi_object_tracker::TrackerDebugger::Settings     debug_settings_;
    rclcpp::Clock::SharedPtr                                      clock_;
    autoware::multi_object_tracker::MultiObjectTrackerInternalState state_;
    std::unique_ptr<autoware::multi_object_tracker::TrackerDebugger> debugger_;

    // One Arrivals port for each channel of the parameter file.
    std::vector<std::unique_ptr<Arrivals<Detections>>> detections_;

    // upstream's timers: the choice of the channel that sets the pace (`publish_rate`) and the publication (10 times `publish_rate`)
    hypha::companions::CycleTimer channel_optimizer_timer_;
    hypha::companions::CycleTimer publish_timer_;

    hypha::DiagnosticUpdater diagnostic_updater_;
};

}  // namespace autoware_multi_object_tracker
