/// The voxel_grid_downsample_filter process: one optional argument, the parameter file.
/// runNode loads it, constructs the node, starts the cycle and maps every way out to its exit code.
#include <hypha/hypha.h>

#include "autoware_voxel_downsample/voxel_grid_downsample_node.h"

int main(int argc, char** argv)
{
    return hypha::runNode<autoware_voxel_downsample::VoxelGridDownsampleNode>(
        argc, argv, "voxel_grid_downsample_filter");
}
