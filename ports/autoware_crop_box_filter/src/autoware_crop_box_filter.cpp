/// The crop_box_filter process: one optional argument, the parameter file.
/// runNode loads it, constructs the node, starts the cycle and maps every way out to its exit code.
#include <hypha/hypha.h>

#include "autoware_crop_box_filter/crop_box_filter_node.h"

int main(int argc, char** argv)
{
    return hypha::runNode<autoware_crop_box_filter::CropBoxFilterNode>(argc, argv, "crop_box_filter");
}
