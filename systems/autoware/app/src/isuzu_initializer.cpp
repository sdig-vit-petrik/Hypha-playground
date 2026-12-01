#include <hypha/hypha.h>

HYPHA_LOG_MODULE_INIT("isuzu_initializer")

#include "autoware_system/isuzu_initializer.h"

namespace autoware_system {

void IsuzuInitializerNode::setup(hypha::Node&)
{
    this->setTrigger(this->gnss_pose_cov);
}

void IsuzuInitializerNode::step(const hypha::CycleTime&)
{
    for (const geometry_msgs::PoseWithCovarianceStamped& message : gnss_pose_cov.samples()) {
        if (!initial_pose_sent_) {
            initialpose.send(message);
            initial_pose_sent_ = true;
            HYPHA_LOG_INFO("the initial pose: {:.3f}, {:.3f} in {}", message.pose.pose.position.x, message.pose.pose.position.y,
                           message.header.frame_id);
        }
    }
    if (const auto result = activate_ekf.result()) {
        ekf_activated_ = result->ok() && result->response().success;
        if (ekf_activated_) {
            HYPHA_LOG_INFO("the EKF is activated");
        } else {
            HYPHA_LOG_WARN("the EKF is not activated yet ({}); calling it again", hypha::describe(*result));
        }
    }
    // Busy while a call is in flight: the next step looks again.
    if (initial_pose_sent_ && !ekf_activated_) {
        static_cast<void>(activate_ekf.call({.data = true}));
    }
}

}  // namespace autoware_system
