/// The pointcloud_based_occupancy_grid_map process: one optional argument, the parameter file.
/// runNode loads it, constructs the node, starts the cycle and maps every way out to its exit code.
#include <hypha/hypha.h>

#include "autoware_probabilistic_occupancy_grid_map/pointcloud_based_occupancy_grid_map_node.h"

int main(int argc, char** argv)
{
    return hypha::runNode<autoware_probabilistic_occupancy_grid_map::PointcloudBasedOccupancyGridMapNode>(
        argc, argv, "pointcloud_based_occupancy_grid_map");
}
