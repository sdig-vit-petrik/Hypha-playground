/// The YOLOX process: one optional argument, the parameter file.
#include <hypha/hypha.h>

#include "autoware_yolox/yolox_node.h"

int main(int argc, char** argv)
{
    return hypha::runNode<autoware_yolox::YoloXNode>(argc, argv, "yolox");
}
