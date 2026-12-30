#include <hypha/hypha.h>

HYPHA_LOG_MODULE_INIT("map_projection_loader")

#include "autoware_map_projection_loader/map_projection_loader_node.h"

#include "autoware/map_projection_loader/map_projection_loader.hpp"

#include <stdexcept>
#include <string>

namespace autoware_map_projection_loader {

namespace {

// The constructor of upstream's MapProjectionLoader: the parameter, the file read, its errors as a refusal to start.
autoware_map_msgs::MapProjectorInfo load()
{
    const std::string yaml_filename =
        hypha::config().required<std::string>("map_projector_info_path", hypha::constraints::nonempty());
    HYPHA_LOG_INFO("map_projector_info_path: {}", yaml_filename);
    try {
        return autoware::map_projection_loader::load_map_projector_info(yaml_filename, std::string());
    } catch (const std::exception& error) {
        throw hypha::ConfigError(std::string("map_projector_info_path '") + yaml_filename + "': " + error.what());
    }
}

}  // namespace

MapProjectionLoaderNode::MapProjectionLoaderNode() : info_(load())
{
    HYPHA_LOG_INFO("Loaded map projector info: {} ({})", info_.projector_type, info_.vertical_datum);
}

void MapProjectionLoaderNode::setup(hypha::Node&)
{
    this->setRate(hypha::Hz(1.0));
}

hypha::State MapProjectionLoaderNode::step(const hypha::CycleTime&)
{
    if (!sent_) {
        map_projector_info.send(info_);
        sent_ = true;
    }
    return hypha::ready();
}

}  // namespace autoware_map_projection_loader
