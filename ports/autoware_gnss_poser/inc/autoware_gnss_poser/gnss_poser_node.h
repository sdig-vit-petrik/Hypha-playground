#pragma once

/// @file
/// GnssPoserNode: the GNSS poser of Autoware (autoware_gnss_poser) as a cycle. It turns the NavSatFix of a GNSS
/// receiver into the pose of the vehicle in the map frame: the position is projected with the projector of the map
/// (MGRS, UTM, local Cartesian, transverse Mercator), its height converted to the vertical datum of the map, and the
/// antenna is put to the base link by the transform between them. The orientation is the one of a GNSS/INS
/// (`use_gnss_ins_orientation`) or the direction of the motion.
/// - fix: Arrivals, the trigger; each fix is a pose, in the order they arrived. Its stamp is its life sign: while it
///   does not change for `stagnation_ms`, the fixes are repeats of the driver's last one and make no pose.
/// - map_projector_info: Latest, what the map projection loader sends once (latched); no silence limit.
/// - autoware_orientation: Latest, the orientation of the GNSS/INS (optional topic; the last one is kept).
/// - gnss_pose, gnss_pose_cov: the pose of the base link in the map frame; gnss_fixed: whether the fix was a fix.
/// - tf: the transform of the map to `gnss_base_frame`, as upstream broadcasts it.
/// - transforms: the transform of the antenna to the base link, looked up at the stamp of the fix.

#include <hypha/tf/transforms.h>
#include <hypha/hypha.h>

#include <autoware_internal_debug_msgs/BoolStamped.h>
#include <autoware_map_msgs/MapProjectorInfo.h>
#include <autoware_sensing_msgs/GnssInsOrientationStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <sensor_msgs/NavSatFix.h>
#include <tf2_msgs/TFMessage.h>

#include "gnss_poser.hpp"

#include <string>

namespace autoware_gnss_poser {

class GnssPoserNode final : public hypha::CycleNode
{
  public:
    Arrivals<sensor_msgs::NavSatFix>                          fix{*this, "fix", perStep(16)};
    Latest<autoware_map_msgs::MapProjectorInfo>               map_projector_info{*this, "map_projector_info"};
    Latest<autoware_sensing_msgs::GnssInsOrientationStamped>  autoware_orientation{*this, "autoware_orientation", optionalTopic, unsupervised};
    // The dynamic transforms come from `tf_topic` (default /tf). A system whose lookups are static or of one frame sets `tf_topic = ""`:
    // only /tf_static is read, so the node takes no part in the /tf it sends (the crop box's UPSTREAM.md).
    hypha::Transforms transforms{
        *this, hypha::tf::DEFAULT_CACHE,
        hypha::TransformTopics{.tf = hypha::config().optional<std::string>("tf_topic", std::string("/tf"))}};

    // one of each for each fix of a step (16: a chunk of the bag at 100 Hz is 10, and a burst is more)
    Output<geometry_msgs::PoseStamped>                       gnss_pose{*this, "gnss_pose", perStep(16)};
    Output<geometry_msgs::PoseWithCovarianceStamped>         gnss_pose_cov{*this, "gnss_pose_cov", perStep(16)};
    Output<autoware_internal_debug_msgs::BoolStamped>        gnss_fixed{*this, "gnss_fixed", perStep(16)};
    Output<tf2_msgs::TFMessage>                              tf{*this, "tf", perStep(16)};

    /// Reads the parameters. @throws hypha::ConfigError for a value that is out of range or missing.
    GnssPoserNode();

    void setup(hypha::Node&) override;
    hypha::State step(const hypha::CycleTime& time) override;

  private:
    autoware::gnss_poser::GNSSPoser::Parameters readParameters() const;

    std::string                                              base_frame_;
    std::string                                              gnss_base_frame_;
    autoware::gnss_poser::GNSSPoser                          poser_;
    // upstream's member before the first message of autoware_orientation: all zero, but the rmse of 1
    autoware_sensing_msgs::GnssInsOrientationStamped         initial_orientation_;
};

}  // namespace autoware_gnss_poser
