#include <hypha/hypha.h>

HYPHA_LOG_MODULE_INIT("isuzu_initializer")

#include "autoware_system/isuzu_initializer.h"

namespace autoware_system {

void IsuzuInitializerNode::setup(hypha::Node&)
{
    this->setTrigger(this->gnss_pose_cov);
}

hypha::State IsuzuInitializerNode::step(const hypha::CycleTime& time)
{
    for (const geometry_msgs::PoseWithCovarianceStamped& message : gnss_pose_cov.samples()) {
        if (!initial_pose_sent_) {
            initialpose.send(message);
            initial_pose_sent_ = true;
            HYPHA_LOG_INFO("the initial pose: {:.3f}, {:.3f} in {}", message.pose.pose.position.x, message.pose.pose.position.y,
                           message.header.frame_id);
        }
    }
    if (activation_) {
        if (const auto reply = activate_ekf.reply(*activation_)) {
            activation_.reset();
            ekf_activated_ = reply->ok() && reply->response.success;
            if (ekf_activated_) {
                HYPHA_LOG_INFO("the EKF is activated");
            } else {
                HYPHA_LOG_WARN("the EKF is not activated yet ({}); calling it again", reply->ok() ? reply->response.message : reply->error);
            }
        } else if (time.now >= activation_deadline_) {
            HYPHA_LOG_WARN("the EKF did not answer in 1 s; calling it again");
            activation_.reset();
        }
    }
    // One call at a time: the next step looks again.
    if (initial_pose_sent_ && !ekf_activated_ && !activation_) {
        std_srvs::SetBool::Request request;
        request.data = true;
        activation_ = activate_ekf.call(request);
        activation_deadline_ = time.now + hypha::Duration::fromSeconds(1.0);
    }
    return ekf_activated_ ? hypha::ready() : hypha::waiting("the EKF is not activated yet");
}

}  // namespace autoware_system
