/// The image_proc rectify process: one optional argument, the parameter file.
#include <hypha/hypha.h>

#include "image_proc_nodes/rectify_node.h"

int main(int argc, char** argv)
{
    return hypha::runNode<image_proc_nodes::RectifyNode>(argc, argv, "image_proc_rectify");
}
