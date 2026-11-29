#pragma once

/// @file
/// IsuzuAdapterNode: what the Isuzu bags need between the GNSS/INS and the localization of the stack, and no Autoware package does.
/// The bag has the fix of the GNSS/INS stamped in GPS time (seconds of the week, not the clock of the bag) and in its own frame POS_REF
/// (which the transform tree of the bag does not hold), and no map: there is no map projection loader. This node
/// - sends each fix again at the time of the step (the clock the bag is played on), in `gnss_frame_id`: a frame of the tree;
/// - sends the projection of the map once, latched (`/map/map_projector_info`): a map whose origin is a point of the route.
/// - fix: Arrivals, the trigger. gnss_fix, map_projector_info: the outputs.
/// The start of the EKF is IsuzuInitializerNode's.

#include <hypha/hypha.h>

#include <autoware_map_msgs/MapProjectorInfo.h>
#include <sensor_msgs/NavSatFix.h>

#include <string>

namespace autoware_system {

class IsuzuAdapterNode final : public hypha::CycleNode
{
  public:
    Arrivals<sensor_msgs::NavSatFix>            fix{*this, "fix", perStep(16)};
    Output<sensor_msgs::NavSatFix>              gnss_fix{*this, "gnss_fix", perStep(16)};
    Output<autoware_map_msgs::MapProjectorInfo> map_projector_info{*this, "map_projector_info", latched};

    /// Reads the parameters. @throws hypha::ConfigError for a value that is out of range or missing.
    IsuzuAdapterNode();

    void setup(hypha::Node&) override;
    void step(const hypha::CycleTime& time) override;

  private:
    std::string                         gnss_frame_id_;
    autoware_map_msgs::MapProjectorInfo projector_info_;
    bool                                projector_info_sent_{false};
};

}  // namespace autoware_system
