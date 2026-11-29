#pragma once

/// @file
/// GroundFilterNode: the ground filter of Autoware (autoware_ground_filter) as a triggered cycle. Every cloud of
/// `input` is filtered by the upstream core, which sends the points that are not ground on `output`, with the input's
/// header.
/// - input: Arrivals, a trigger. A queue of max_queue_size clouds, each read in place, where it arrived (a view).
/// - output: the cloud without the ground. A cloud the core refuses (an incompatible layout, an empty cloud) is logged
///   as an error and nothing is sent.
/// The vehicle (`wheel_base_m`, `vehicle_height_m`) is in the parameter file: upstream read it from the vehicle
/// description of autoware_vehicle_info_utils.

#include <hypha/hypha.h>

#include <sensor_msgs/PointCloud2.h>

#include "ground_filter.hpp"

#include <memory>

namespace autoware_ground_filter {

class GroundFilterNode final : public hypha::CycleNode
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

    /// Reads the parameters. @throws hypha::ConfigError for a value that is out of range or missing.
    GroundFilterNode();

    void setup(hypha::Node&) override;
    void step(const hypha::CycleTime& time) override;

    const autoware::ground_filter::GroundFilterParameter& parameters() const
    {
        return param_;
    }

  private:
    void inputCallback(const PointCloud2ConstPtr& cloud);

    autoware::ground_filter::GroundFilterParameter         param_;
    std::unique_ptr<autoware::ground_filter::GroundFilter> ground_filter_;
};

}  // namespace autoware_ground_filter
