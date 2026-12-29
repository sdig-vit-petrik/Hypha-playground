#pragma once

/// @file
/// MapProjectionLoaderNode: the map projection loader of Autoware (autoware_map_projection_loader) as a cycle. It reads the projection
/// of the map from `map_projector_info_path` (the map_projector_info.yaml of an Autoware map) when it is constructed, and sends it
/// once, latched, on `map_projector_info` (`/map/map_projector_info`): a node that starts later gets it, as upstream's transient local
/// publisher gives it. A file that is missing or not a projection stops the node from starting (exit 78).
/// The cycle steps once a second (it has no input); its first step sends.

#include <hypha/hypha.h>

#include <autoware_map_msgs/MapProjectorInfo.h>

namespace autoware_map_projection_loader {

class MapProjectionLoaderNode final : public hypha::CycleNode
{
  public:
    Output<autoware_map_msgs::MapProjectorInfo> map_projector_info{*this, "map_projector_info", latched};

    /// Reads the file. @throws hypha::ConfigError for a file that is missing or not a projection.
    MapProjectionLoaderNode();

    void setup(hypha::Node&) override;
    hypha::State step(const hypha::CycleTime& time) override;

    const autoware_map_msgs::MapProjectorInfo& info() const { return info_; }

  private:
    autoware_map_msgs::MapProjectorInfo info_;
    bool                                sent_{false};
};

}  // namespace autoware_map_projection_loader
