/// The shape_estimation process: one optional argument, the parameter file.
#include <hypha/hypha.h>

#include "autoware_shape_estimation/shape_estimation_node.h"

int main(int argc, char** argv)
{
    return hypha::runNode<autoware_shape_estimation::ShapeEstimationNode>(argc, argv, "shape_estimation");
}
