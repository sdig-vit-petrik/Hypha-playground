/// The roi_cluster_fusion process: one optional argument, the parameter file.
#include <hypha/hypha.h>

#include "autoware_image_projection_based_fusion/roi_cluster_fusion_node.h"

int main(int argc, char** argv)
{
    return hypha::runNode<autoware_image_projection_based_fusion::RoiClusterFusionNode>(argc, argv, "roi_cluster_fusion");
}
