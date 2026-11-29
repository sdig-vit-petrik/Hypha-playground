/// The image_proc resize process: one optional argument, the parameter file.
#include <hypha/hypha.h>

#include "image_proc_nodes/resize_node.h"

int main(int argc, char** argv)
{
    return hypha::runNode<image_proc_nodes::ResizeNode>(argc, argv, "image_proc_resize");
}
