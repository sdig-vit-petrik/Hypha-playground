#include <hypha/hypha.h>
#include <hypha/companions/node_state.h>

HYPHA_LOG_MODULE_INIT("detected_object_feature_remover")

#include "autoware_detected_object_feature_remover/feature_remover_node.h"

namespace autoware_detected_object_feature_remover {

// The parameter of the constructor of DetectedObjectFeatureRemover (detected_object_feature_remover_node.cpp), by its name.
DetectedObjectFeatureRemoverNode::DetectedObjectFeatureRemoverNode()
: convert_params_{.run_convex_hull_conversion = hypha::config().required<bool>("run_convex_hull_conversion")}
{
}

void DetectedObjectFeatureRemoverNode::setup(hypha::Node&)
{
    this->setTrigger(this->input);
}

hypha::State DetectedObjectFeatureRemoverNode::step(const hypha::CycleTime&)
{
    for (const ObjectsWithFeature& message : input.samples()) {
        Objects objects;
        autoware::detected_object_feature_remover::convert::convertToDetectedObjects(message, objects, convert_params_);
        output.send(objects);
    }
    return hypha::companions::stateOf(input, "set of objects");
}

}  // namespace autoware_detected_object_feature_remover
