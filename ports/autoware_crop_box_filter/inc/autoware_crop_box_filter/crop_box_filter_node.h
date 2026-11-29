#pragma once

/// @file
/// CropBoxFilterNode: the crop box filter of Autoware (autoware_crop_box_filter) as a triggered cycle.
/// Every cloud of `input` is moved into `input_frame` (when it is in another), cropped by the box, and moved into
/// `output_frame` (when that is another); the result is sent on `output`, with the input's stamp.
/// - input: Arrivals, a trigger. A queue of max_queue_size clouds, each read in place, where it arrived (a view).
/// - output: the cropped cloud.
/// - crop_box_polygon: the box as a polygon in `input_frame`, for a display. Optional.
/// - transforms: the two transforms (input_pointcloud_frame -> input_frame, input_frame -> output_frame) are looked
///   up when a cloud arrives, until they are found (upstream waited for them for a second when it started, and went
///   on without when they did not come). A cloud that arrives while one is missing is not cropped: it would be in
///   the wrong frame. It is logged as an error, as upstream's missing transform was.

#include <hypha/cycle_transforms.h>
#include <hypha/hypha.h>

#include <geometry_msgs/PolygonStamped.h>
#include <sensor_msgs/PointCloud2.h>

#include "crop_box_filter.hpp"

#include <optional>
#include <string>

namespace autoware_crop_box_filter {

class CropBoxFilterNode final : public hypha::CycleNode
{
  public:
    using PointCloud2 = sensor_msgs::PointCloud2;
    using PointCloud2ConstPtr = hypha::ViewPtr<PointCloud2>;

    // the SDK's policy of a point cloud at both ends: a topic refuses a port that names another one, so nodes that read each
    // other's clouds agree on it (hypha::cloudQos)
    Arrivals<hypha::View<PointCloud2>> input{
        *this, "input", hypha::cloudQos,
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3)))};
    // one output for each cloud of a step: the bound of the queue
    Output<PointCloud2> output{
        *this, "output", hypha::cloudQos,
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3))),
        maxPayloadDynamic(hypha::config().required<uint64_t>(
            "cloud_max_bytes", hypha::constraints::range(1, 1 << 30)))};
    Output<geometry_msgs::PolygonStamped> crop_box_polygon{*this, "crop_box_polygon", optionalTopic, perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3)))};
    // The dynamic transforms come from `tf_topic` (default /tf): a node that steps on sparse clouds has to drain the topic at each
    // step (a lockstep run stops it when more than 32 samples are pending), so a system whose frames are static, or the same, names
    // a topic that nobody sends (UPSTREAM.md).
    hypha::Transforms                     transforms{
        *this, hypha::Duration::fromNanos(static_cast<int64_t>(HYPHA_DEFAULT_TF_CACHE_NANOS)),
        hypha::TransformTopics{.tf = hypha::config().optional<std::string>("tf_topic", std::string("/tf"))}};

    /// Reads the parameters. @throws hypha::ConfigError for a value that is out of range or missing.
    CropBoxFilterNode();

    void setup(hypha::Node&) override;
    void step(const hypha::CycleTime& time) override;

    /// The box and the frames, as read.
    const autoware::crop_box_filter::CropBoxFilterConfig& config() const
    {
        return config_;
    }
    /// True once every transform that the frames need was found.
    bool transformsReady() const
    {
        return (!need_preprocess_ || config_.preprocess_transform.has_value()) &&
               (!need_postprocess_ || config_.postprocess_transform.has_value());
    }

  private:
    void inputCallback(const PointCloud2ConstPtr& cloud, const hypha::CycleTime& time);
    /// Looks up the transforms that are still missing; true when none is.
    bool resolveTransforms();

    autoware::crop_box_filter::CropBoxFilterConfig                  config_;
    std::optional<autoware::crop_box_filter::CropBoxFilter>         crop_box_filter_;
    std::string                                                     input_pointcloud_frame_;
    std::string                                                     tf_input_frame_;
    std::string                                                     output_frame_;
    bool                                                            need_preprocess_;
    bool                                                            need_postprocess_;
};

}  // namespace autoware_crop_box_filter
