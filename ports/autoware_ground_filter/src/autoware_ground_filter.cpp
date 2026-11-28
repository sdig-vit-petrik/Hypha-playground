/// The ground_filter process: one optional argument, the parameter file.
/// runNode loads it, constructs the node, starts the cycle and maps every way out to its exit code.
#include <hypha/hypha.h>

#include "autoware_ground_filter/ground_filter_node.h"

int main(int argc, char** argv)
{
    return hypha::runNode<autoware_ground_filter::GroundFilterNode>(argc, argv, "ground_filter");
}
