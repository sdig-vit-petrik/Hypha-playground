#pragma once

/// @file
/// IsuzuInitializerNode: what starts the localization of the stack on the Isuzu bags (systems/autoware/app/inc/autoware_system/isuzu_initializer.h
/// of the Hypha side, the same logic). The first pose of the GNSS poser with a covariance (x, y and yaw variances above 0) is sent as
/// the initial pose of the EKF, once, and the EKF is then
/// activated through its trigger service, as Autoware's pose initializer does. A call that fails, or has no reply within 1 s, is made again at
/// the next pose of the poser. One call is in flight at a time.
///
/// The node assumes a single-threaded executor (the executable of rclcpp_components_register_node spins one): its members are not locked.

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <cstdint>
#include <optional>
#include <string>

namespace compare_adapters {

class IsuzuInitializerNode : public rclcpp::Node
{
  public:
    explicit IsuzuInitializerNode(const rclcpp::NodeOptions& options);

  private:
    void onPose(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr& message);

    bool initial_pose_sent_{false};
    bool ekf_activated_{false};
    bool wait_for_subscriber_;
    std::optional<int64_t> activation_;  // the call in flight (its request id: int64_t, as rclcpp::Client::async_send_request and remove_pending_request have it)
    rclcpp::Time activation_deadline_{0, 0, RCL_ROS_TIME};

    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_gnss_pose_cov_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pub_initialpose_;
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr activate_ekf_;
};

}  // namespace compare_adapters
