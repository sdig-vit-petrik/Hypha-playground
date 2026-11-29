#include <hypha/hypha.h>

HYPHA_LOG_MODULE_INIT("isuzu_initializer")

#include "autoware_system/isuzu_initializer.h"

#include <cmath>

namespace autoware_system {

namespace {
namespace constraints = hypha::constraints;
}

IsuzuInitializerNode::IsuzuInitializerNode()
: vehicle_frame_id_(hypha::config().required<std::string>("vehicle_frame_id", constraints::nonempty())),
  speed_window_s_(hypha::config().required<double>("speed_window_s", constraints::positive())),
  speed_variance_(hypha::config().required<double>("speed_variance", constraints::positive()))
{
}

void IsuzuInitializerNode::setup(hypha::Node&)
{
    this->setTrigger(this->gnss_pose_cov);
}

void IsuzuInitializerNode::step(const hypha::CycleTime&)
{
    for (const geometry_msgs::PoseWithCovarianceStamped& message : gnss_pose_cov.samples()) {
        // the first pose of the poser starts the EKF
        if (!initial_pose_sent_) {
            initialpose.send(message);
            initial_pose_sent_ = true;
            HYPHA_LOG_INFO("the initial pose: {:.3f}, {:.3f} in {}", message.pose.pose.position.x, message.pose.pose.position.y,
                           message.header.frame_id);
        }

        // the speed: the distance of the poses of the last speed_window_s, over their time. The oldest pose that is
        // at least that old is the start; the vehicle goes forward.
        const int64_t now = static_cast<int64_t>(message.header.stamp.secs) * 1'000'000'000LL + message.header.stamp.nsecs;
        const int64_t window = static_cast<int64_t>(speed_window_s_ * 1e9);
        poses_.push_back({now, message.pose.pose.position.x, message.pose.pose.position.y});
        while (poses_.size() > 1 && now - poses_[1].nanos >= window) {
            poses_.pop_front();
        }
        const PoseSample& from = poses_.front();
        if (now - from.nanos >= window) {
            geometry_msgs::TwistWithCovarianceStamped twist;
            twist.header.stamp = message.header.stamp;
            twist.header.frame_id = vehicle_frame_id_;
            twist.twist.twist.linear.x = std::hypot(message.pose.pose.position.x - from.x, message.pose.pose.position.y - from.y) /
                                         (static_cast<double>(now - from.nanos) * 1e-9);
            twist.twist.covariance[0] = speed_variance_;
            vehicle_twist.send(twist);
        }
    }
}

}  // namespace autoware_system
