#include <hypha/hypha.h>

HYPHA_LOG_MODULE_INIT("voxel_grid_downsample_filter")

#include "autoware_voxel_downsample/voxel_grid_downsample_node.h"

namespace autoware_voxel_downsample {

void VoxelGridDownsampleNode::setup(hypha::Node&)
{
    this->setTrigger(this->input);
}

void VoxelGridDownsampleNode::step(const hypha::CycleTime&)
{
    for (const PointCloud2& sample : this->input.samples()) {
        // The core takes a shared pointer to the cloud, so the sample is copied once here.
        this->inputCallback(std::make_shared<const PointCloud2>(sample));
    }
}

void VoxelGridDownsampleNode::inputCallback(const PointCloud2ConstPtr& cloud)
{
    auto result = this->filter_core_.filter(cloud);
    if (!result) {
        HYPHA_LOG_ERROR("[input_callback] {}", result.error());
        return;
    }
    this->output.send(result.value());
}

}  // namespace autoware_voxel_downsample
