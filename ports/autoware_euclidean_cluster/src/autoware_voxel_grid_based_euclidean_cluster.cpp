/// The voxel_grid_based_euclidean_cluster process: one optional argument, the parameter file.
/// runNode loads it, constructs the node, starts the cycle and maps every way out to its exit code.
#include <hypha/hypha.h>

#include "autoware_euclidean_cluster/cluster_node.h"

int main(int argc, char** argv)
{
    return hypha::runNode<autoware_euclidean_cluster::VoxelGridBasedEuclideanClusterNode>(
        argc, argv, "voxel_grid_based_euclidean_cluster");
}
