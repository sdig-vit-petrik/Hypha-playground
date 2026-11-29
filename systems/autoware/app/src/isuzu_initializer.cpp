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
}

}  // namespace autoware_system
