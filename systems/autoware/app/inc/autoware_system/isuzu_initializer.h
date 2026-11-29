#pragma once

/// @file
/// IsuzuInitializerNode: what starts the localization of the stack on the Isuzu bags, where Autoware has its pose initializer (which needs
/// the API of Autoware, a map for the height and a scan matcher, none of which the system has yet). The first pose of the GNSS poser is sent
/// as the initial pose of the EKF, once. The EKF is activated by its service, which the launch (or the test) calls.
/// - gnss_pose_cov: Arrivals, the trigger. initialpose: the output.

#include <hypha/hypha.h>

#include <geometry_msgs/PoseWithCovarianceStamped.h>

namespace autoware_system {

class IsuzuInitializerNode final : public hypha::CycleNode
{
  public:
    Arrivals<geometry_msgs::PoseWithCovarianceStamped> gnss_pose_cov{*this, "gnss_pose_cov", perStep(16)};
    Output<geometry_msgs::PoseWithCovarianceStamped>   initialpose{*this, "initialpose"};

    void setup(hypha::Node&) override;
    void step(const hypha::CycleTime& time) override;

    bool initialPoseSent() const { return initial_pose_sent_; }

  private:
    bool initial_pose_sent_{false};
};

}  // namespace autoware_system
