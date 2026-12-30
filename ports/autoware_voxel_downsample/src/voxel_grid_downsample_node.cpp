#include <hypha/hypha.h>
#include <hypha/companions/node_state.h>

HYPHA_LOG_MODULE_INIT("voxel_grid_downsample_filter")

#include "autoware_voxel_downsample/voxel_grid_downsample_node.h"

namespace autoware_voxel_downsample {

void VoxelGridDownsampleNode::setup(hypha::Node&)
{
    this->setTrigger(this->input);
}

hypha::State VoxelGridDownsampleNode::step(const hypha::CycleTime&)
{
    // Each cloud is read where it arrived: the core takes the view as its shared pointer.
    for (const PointCloud2ConstPtr& cloud : this->input.samples()) {
        this->inputCallback(cloud);
    }
    return hypha::companions::stateOf(this->input, "cloud");
}

void VoxelGridDownsampleNode::inputCallback(const PointCloud2ConstPtr& cloud)
{
    // The core writes the filtered cloud into a loan of the output: its points are at most the
    // input's, and the send shrinks it to those it wrote. Without a loan, a message as before.
    PointCloud2 head;
    head.header = cloud->header;
    head.fields = cloud->fields;
    auto loan = this->output.loan(std::move(head), cloud->data.size());
    if (!loan) {
        auto result = this->filter_core_.filter(cloud);
        if (!result) {
            HYPHA_LOG_ERROR("[input_callback] {}", result.error());
            return;
        }
        this->output.send(result.value());
        return;
    }
    auto result = this->filter_core_.filter(cloud, loan->message(), loan->data());
    if (!result) {
        HYPHA_LOG_ERROR("[input_callback] {}", result.error());
        return;
    }
    const size_t used = loan->message().row_step;
    this->output.send(std::move(*loan), used);
}

}  // namespace autoware_voxel_downsample
