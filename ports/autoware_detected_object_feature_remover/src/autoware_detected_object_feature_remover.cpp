/// The detected_object_feature_remover process: one optional argument, the parameter file.
#include <hypha/hypha.h>

#include "autoware_detected_object_feature_remover/feature_remover_node.h"

int main(int argc, char** argv)
{
    return hypha::runNode<autoware_detected_object_feature_remover::DetectedObjectFeatureRemoverNode>(
        argc, argv, "detected_object_feature_remover");
}
