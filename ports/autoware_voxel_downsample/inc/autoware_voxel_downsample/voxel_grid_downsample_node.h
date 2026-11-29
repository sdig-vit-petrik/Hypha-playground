#pragma once

/// @file
/// VoxelGridDownsampleNode: the voxel grid downsample filter of Autoware (autoware_downsample_filters)
/// as a triggered cycle. Every cloud of `input` is filtered by the upstream core and the result
/// is sent on `output`; its header (stamp and frame) is the input's, as upstream sets it.
/// - input: Arrivals, a trigger. A queue of max_queue_size clouds (the upstream subscription depth),
///   each read in place, where it arrived (a view, Hypha #255).
/// - output: the filtered cloud, written by the core into a loan of the output and sent shrunk.
///   A cloud the core refuses is logged and nothing is sent.

#include <hypha/hypha.h>

#include <sensor_msgs/PointCloud2.h>

#include "autoware_voxel_downsample/qos.h"
#include "voxel_grid_downsample_filter/voxel_grid_downsample_filter.hpp"

#include <memory>

namespace autoware_voxel_downsample {

class VoxelGridDownsampleNode final : public hypha::CycleNode
{
  public:
    using PointCloud2 = sensor_msgs::PointCloud2;
    using PointCloud2ConstPtr = hypha::ViewPtr<PointCloud2>;

    Arrivals<hypha::View<PointCloud2>> input{
        *this, "input",
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3)))};
    // one output for each cloud of a step: the bound of the queue
    Output<PointCloud2> output{
        *this, "output",
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3))),
        maxPayloadDynamic(hypha::config().required<uint64_t>(
            "cloud_max_bytes", hypha::constraints::range(1, 1 << 30)))};

    /// Reads the voxel sizes. The parameter file is loaded before the application is
    /// constructed, so a refused value stops the start with exit 78.
    VoxelGridDownsampleNode()
    : filter_core_(autoware::downsample_filters::VoxelGridDownsampleFilter::Parameters{
        static_cast<float>(
          hypha::config().required<double>("voxel_size_x", hypha::constraints::positive())),
        static_cast<float>(
          hypha::config().required<double>("voxel_size_y", hypha::constraints::positive())),
        static_cast<float>(
          hypha::config().required<double>("voxel_size_z", hypha::constraints::positive()))})
    {
    }

    void setup(hypha::Node&) override;
    void step(const hypha::CycleTime& time) override;

  private:
    /// Filters one cloud and sends the result (upstream's input_callback).
    void inputCallback(const PointCloud2ConstPtr& cloud);

    autoware::downsample_filters::VoxelGridDownsampleFilter filter_core_;
};

}  // namespace autoware_voxel_downsample
