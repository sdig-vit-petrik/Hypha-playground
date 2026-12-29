#pragma once

/// @file
/// LvxClientReplayNode: the Applanix POS LV driver of Autoware (autowarefoundation/applanix, `lvx_client`) on recorded GSOF records. The
/// driver reads the GSOF stream of the device over TCP and, for each record of the INS solution (GSOF 49), publishes the fix, the odometry
/// (and its transform), the IMU, the orientation of Autoware and the twist, with the RMS of the last GSOF 50; a bag holds those records
/// as the driver published them. This node takes them from the bag and does what the driver does with each, with upstream's
/// conversions, in upstream's order. The TCP client is not here.
/// - gsof.ins_solution_49: Arrivals, the trigger. gsof.ins_solution_rms_50: Latest, optional (the last one is in use, as upstream's).
/// - gnss.fix, odom, imu_raw, autoware_orientation, twist_with_covariance, gsof.* (the records again), tf: upstream's outputs, each
///   switched by upstream's parameters (publish_ros_msgs, publish_autoware_msgs, publish_twist_msgs, publish_gsof_msgs, publish_tf).
/// - set_origin, reset_origin: upstream's services, as request and reply topics (ports/request_reply), the origin of the local
///   Cartesian plane of the odometry.

#include <hypha/hypha.h>

#include <applanix_msgs/NavigationPerformanceGsof50.h>
#include <applanix_msgs/NavigationSolutionGsof49.h>
#include <applanix_msgs/SetOrigin.h>
#include <autoware_sensing_msgs/GnssInsOrientationStamped.h>
#include <geometry_msgs/TwistWithCovarianceStamped.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/NavSatFix.h>
#include <std_srvs/Empty.h>
#include <tf2_msgs/TFMessage.h>

#include "applanix_driver/gsof/message.h"
#include "request_reply/request_reply.h"
#include "util/ros_time_source.h"

#include <GeographicLib/LocalCartesian.hpp>
#include <GeographicLib/UTMUPS.hpp>

#include <optional>
#include <string>

namespace applanix_driver_replay {

class LvxClientReplayNode final : public hypha::CycleNode
{
  public:
    Arrivals<applanix_msgs::NavigationSolutionGsof49>  ins_solution_49{*this, "gsof.ins_solution_49", perStep(16)};
    Latest<applanix_msgs::NavigationPerformanceGsof50> ins_solution_rms_50{*this, "gsof.ins_solution_rms_50", optionalTopic, unsupervised};

    Output<sensor_msgs::NavSatFix>                          navsat{*this, "gnss.fix", optionalTopic, perStep(16)};
    Output<nav_msgs::Odometry>                              odometry{*this, "odom", optionalTopic, perStep(16)};
    Output<sensor_msgs::Imu>                                imu{*this, "imu_raw", optionalTopic, perStep(16)};
    Output<autoware_sensing_msgs::GnssInsOrientationStamped> orientation{*this, "autoware_orientation", optionalTopic, perStep(16)};
    Output<geometry_msgs::TwistWithCovarianceStamped>       twist{*this, "twist_with_covariance", optionalTopic, perStep(16)};
    Output<applanix_msgs::NavigationSolutionGsof49>         gsof_49{*this, "gsof.ins_solution_49", optionalTopic, perStep(16)};
    Output<applanix_msgs::NavigationPerformanceGsof50>      gsof_50{*this, "gsof.ins_solution_rms_50", optionalTopic, perStep(16)};
    Output<tf2_msgs::TFMessage>                             tf{*this, "tf", optionalTopic, perStep(16)};
    request_reply::Server<applanix_msgs::SetOrigin>         set_origin{*this, "set_origin"};
    request_reply::Server<std_srvs::Empty>                  reset_origin{*this, "reset_origin"};

    /// Reads the parameters. @throws hypha::ConfigError for a value that is out of range or missing.
    LvxClientReplayNode();

    void setup(hypha::Node&) override;
    hypha::State step(const hypha::CycleTime& time) override;

    bool hasLocalCartesian() const { return local_cartesian_.has_value(); }

  private:
    hypha_msgs::RosTime rosTimestamp(const applanix_driver::gsof::GpsTime& gps_time, const hypha::CycleTime& time) const;
    void                onInsSolution(const applanix_msgs::NavigationSolutionGsof49& message, const hypha::CycleTime& time);
    void                serve();

    std::string parent_frame_id_;
    std::string child_frame_id_;
    std::string base_frame_id_;
    std::string gnss_ins_frame_id_;
    bool        publish_gsof_msgs_;
    bool        publish_ros_msgs_;
    bool        publish_autoware_msgs_;
    bool        publish_twist_msgs_;
    bool        enable_ned2enu_transform_;
    bool        global_pose_;
    bool        publish_tf_;
    util::RosTimeSource time_source_;

    std::optional<GeographicLib::LocalCartesian>      local_cartesian_;
    // upstream's member, which nothing sets: GeographicLib::UTMUPS has static functions only (and no constructor), and toOdometry calls
    // one of them through the reference it is given (UPSTREAM.md, "Upstream's own bugs")
    std::optional<GeographicLib::UTMUPS>              utm_;
    std::optional<applanix_driver::gsof::InsSolution>    ins_solution_;
    std::optional<applanix_driver::gsof::InsSolutionRms> ins_solution_rms_;
};

}  // namespace applanix_driver_replay
