#include "compare_adapters/isuzu_initializer_node.hpp"

#include <chrono>

#include <rclcpp_components/register_node_macro.hpp>

namespace compare_adapters {

// The topics and the service are those of systems/autoware/config/isuzu_initializer.toml (the service as its request and reply topics there).
IsuzuInitializerNode::IsuzuInitializerNode(const rclcpp::NodeOptions& options) : rclcpp::Node("isuzu_initializer", options)
{
    const auto gnss_pose_cov = declare_parameter("gnss_pose_cov_topic", std::string("/sensing/gnss/pose_with_covariance"));
    const auto initialpose = declare_parameter("initialpose_topic", std::string("/initialpose"));
    const auto service = declare_parameter("activate_ekf_service", std::string("/localization/pose_twist_fusion_filter/trigger_node_srv"));
    // Hypha's request and reply topics are not lost when the EKF is not there yet; a published ROS 2 sample is, so the pose waits for the
    // EKF's subscription (the one thing the DDS discovery adds).
    wait_for_subscriber_ = declare_parameter("wait_for_subscriber", true);

    // initialpose: the QoS of Autoware's pose initializer and the EKF's subscription (depth 1)
    pub_initialpose_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(initialpose, rclcpp::QoS(1));
    activate_ekf_ = create_client<std_srvs::srv::SetBool>(service);
    // the trigger: the poser's pose, queued as the system queues it (16 per step)
    sub_gnss_pose_cov_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        gnss_pose_cov, rclcpp::QoS(16),
        [this](const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr message) { onPose(message); });
}

void IsuzuInitializerNode::onPose(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr& message)
{
    if (!initial_pose_sent_) {
        // The first pose that carries a covariance. Until the bag's first GSOF 50 (about 114 ms in), the driver's orientation has no RMS,
        // so the poser's yaw variance is 0: an initial pose with a zero variance, followed by pose measurements with a zero variance,
        // leaves the EKF's innovation covariance singular (LLT decomposition failed), and in some runs its state turns NaN. Hypha's first
        // pose comes after the map projection info, which its loader sends about 0.3 s in, so it always has the GSOF 50's covariance.
        const auto& covariance = message->pose.covariance;
        if (!(covariance[0] > 0.0 && covariance[7] > 0.0 && covariance[35] > 0.0)) {
            return;  // x, y and yaw: the next pose looks again
        }
        if (wait_for_subscriber_ && pub_initialpose_->get_subscription_count() == 0) {
            return;  // the next pose looks again
        }
        pub_initialpose_->publish(*message);
        initial_pose_sent_ = true;
        RCLCPP_INFO(get_logger(), "the initial pose: %.3f, %.3f in %s", message->pose.pose.position.x, message->pose.pose.position.y,
                    message->header.frame_id.c_str());
    }
    // One call at a time: a call in flight that has no reply in 1 s is given up, and the next pose calls again.
    if (activation_ && now() >= activation_deadline_) {
        RCLCPP_WARN(get_logger(), "the EKF did not answer in 1 s; calling it again");
        activate_ekf_->remove_pending_request(*activation_);
        activation_.reset();
    }
    if (initial_pose_sent_ && !ekf_activated_ && !activation_) {
        if (!activate_ekf_->service_is_ready()) {
            return;  // not discovered yet: the next pose calls
        }
        auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
        request->data = true;
        const auto result = activate_ekf_->async_send_request(
            request, [this](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future) {
                activation_.reset();
                const auto response = future.get();
                ekf_activated_ = response->success;
                if (ekf_activated_) {
                    RCLCPP_INFO(get_logger(), "the EKF is activated");
                } else {
                    RCLCPP_WARN(get_logger(), "the EKF is not activated yet (%s); calling it again", response->message.c_str());
                }
            });
        activation_ = result.request_id;
        activation_deadline_ = now() + rclcpp::Duration(1, 0);
    }
}

}  // namespace compare_adapters

RCLCPP_COMPONENTS_REGISTER_NODE(compare_adapters::IsuzuInitializerNode)
