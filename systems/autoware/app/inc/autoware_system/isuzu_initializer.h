#pragma once

/// @file
/// IsuzuInitializerNode: what starts the localization of the stack on the Isuzu bags, where Autoware has its pose initializer (which needs
/// the API of Autoware, a map for the height and a scan matcher, none of which the system has yet). The first pose of the GNSS poser is sent
/// as the initial pose of the EKF, once, and the EKF is then activated through its service, as the pose initializer does (a call that fails,
/// or has no reply within 1 s, is made again at the next step). A node built again after a loop of the bag sends both again.
/// - gnss_pose_cov: Arrivals, the trigger. initialpose: the output. activate_ekf: the client of the EKF's trigger_node service, as request
///   and reply topics (ports/request_reply).

#include <hypha/hypha.h>

#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <std_srvs/SetBool.h>

#include <request_reply/request_reply.h>

#include <cstdint>
#include <optional>

namespace autoware_system {

class IsuzuInitializerNode final : public hypha::CycleNode
{
  public:
    Arrivals<geometry_msgs::PoseWithCovarianceStamped> gnss_pose_cov{*this, "gnss_pose_cov", perStep(16)};
    Output<geometry_msgs::PoseWithCovarianceStamped>   initialpose{*this, "initialpose"};
    request_reply::Client<std_srvs::SetBool>           activate_ekf{*this, "activate_ekf"};

    void setup(hypha::Node&) override;
    hypha::State step(const hypha::CycleTime& time) override;

    bool initialPoseSent() const { return initial_pose_sent_; }

  private:
    bool                    initial_pose_sent_{false};
    bool                    ekf_activated_{false};
    std::optional<uint64_t> activation_;           // the call in flight
    hypha::Time             activation_deadline_;  // when it is given up
};

}  // namespace autoware_system
