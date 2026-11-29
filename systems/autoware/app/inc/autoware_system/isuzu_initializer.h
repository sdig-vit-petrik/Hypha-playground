#pragma once

/// @file
/// IsuzuInitializerNode: what starts the localization of the stack on the Isuzu bags, where upstream has the pose initializer and the
/// vehicle's velocity report. The pose initializer needs a vehicle interface and a map the bag does not have, and the bag has no
/// velocity report of the vehicle. From the poses of the GNSS poser this node
/// - sends the first pose as the initial pose of the EKF, once;
/// - sends the speed of the vehicle as its twist (the stand-in of the velocity report): the distance the poses went over
///   `speed_window_s`, forward, as the INS speed was in the earlier example.
/// The EKF is activated by its service, which the launch (or the test) calls.
/// - gnss_pose_cov: Arrivals, the trigger. initialpose, vehicle_twist: the outputs.

#include <hypha/hypha.h>

#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TwistWithCovarianceStamped.h>

#include <cstdint>
#include <deque>
#include <string>

namespace autoware_system {

class IsuzuInitializerNode final : public hypha::CycleNode
{
  public:
    Arrivals<geometry_msgs::PoseWithCovarianceStamped> gnss_pose_cov{*this, "gnss_pose_cov", perStep(16)};
    Output<geometry_msgs::PoseWithCovarianceStamped>   initialpose{*this, "initialpose"};
    Output<geometry_msgs::TwistWithCovarianceStamped>  vehicle_twist{*this, "vehicle_twist", perStep(16)};

    /// Reads the parameters. @throws hypha::ConfigError for a value that is out of range or missing.
    IsuzuInitializerNode();

    void setup(hypha::Node&) override;
    void step(const hypha::CycleTime& time) override;

    bool initialPoseSent() const { return initial_pose_sent_; }

  private:
    struct PoseSample
    {
        int64_t nanos;
        double  x;
        double  y;
    };

    std::string            vehicle_frame_id_;
    double                 speed_window_s_;
    double                 speed_variance_;
    std::deque<PoseSample> poses_;
    bool                   initial_pose_sent_{false};
};

}  // namespace autoware_system
