/// The map_projection_loader process: one optional argument, the parameter file.
#include <hypha/hypha.h>

#include "autoware_map_projection_loader/map_projection_loader_node.h"

int main(int argc, char** argv)
{
    return hypha::runNode<autoware_map_projection_loader::MapProjectionLoaderNode>(argc, argv, "map_projection_loader");
}
