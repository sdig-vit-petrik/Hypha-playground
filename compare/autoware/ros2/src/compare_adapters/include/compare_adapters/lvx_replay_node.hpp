#pragma once

/// @file
/// LvxReplayNode: the lvx_client of the Applanix driver (autowarefoundation/applanix) on the GSOF records a bag holds, as the Hypha port
/// (ports/applanix_driver, systems/autoware/config/lvx_client.toml) runs it. It gets the INS solution (GSOF 49) and its RMS (GSOF 50) as the
/// driver published them and does, for each GSOF 49, what upstream's callbacks registered for it do, in their order, with upstream's conversions.
/// The parameters are upstream's names; their defaults are the system's file. An output whose topic is empty is computed and not published
/// (the Hypha config turns the same outputs off by an empty topic).

#include <applanix_msgs/msg/navigation_performance_gsof50.hpp>
#include <applanix_msgs/msg/navigation_solution_gsof49.hpp>
#include <applanix_msgs/srv/set_origin.hpp>
#include <autoware_sensing_msgs/msg/gnss_ins_orientation_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_srvs/srv/empty.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include <GeographicLib/LocalCartesian.hpp>
#include <GeographicLib/UTMUPS.hpp>

#include <optional>
#include <string>

#include "applanix_driver/gsof/message.h"
#include "util/ros_time_source.h"

namespace compare_adapters {

class LvxReplayNode : public rclcpp::Node
{
  public:
    explicit LvxReplayNode(const rclcpp::NodeOptions& options);

  private:
    void onGsof49(const applanix_msgs::msg::NavigationSolutionGsof49& message);
    void onGsof50(const applanix_msgs::msg::NavigationPerformanceGsof50& message);
    rclcpp::Time rosTimestamp(const applanix_driver::gsof::GpsTime& gps_time);

    std::string parent_frame_id_, child_frame_id_, base_frame_id_, gnss_ins_frame_id_;
    bool publish_gsof_msgs_, publish_ros_msgs_, publish_autoware_msgs_, publish_twist_msgs_;
    bool enable_ned2enu_transform_, global_pose_, publish_tf_;
    util::RosTimeSource time_source_;

    std::optional<applanix_driver::gsof::InsSolution> ins_solution_;
    std::optional<applanix_driver::gsof::InsSolutionRms> ins_solution_rms_;
    std::optional<GeographicLib::LocalCartesian> local_cartesian_;
    std::optional<GeographicLib::UTMUPS> utm_;  // as upstream's: never set (UPSTREAM.md of the applanix port, "Upstream's own bugs")

    rclcpp::Subscription<applanix_msgs::msg::NavigationSolutionGsof49>::SharedPtr sub_gsof_49_;
    rclcpp::Subscription<applanix_msgs::msg::NavigationPerformanceGsof50>::SharedPtr sub_gsof_50_;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr pub_navsat_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
    rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr pub_tf_;
    rclcpp::Publisher<applanix_msgs::msg::NavigationSolutionGsof49>::SharedPtr pub_gsof_49_;
    rclcpp::Publisher<applanix_msgs::msg::NavigationPerformanceGsof50>::SharedPtr pub_gsof_50_;
    rclcpp::Publisher<autoware_sensing_msgs::msg::GnssInsOrientationStamped>::SharedPtr pub_orientation_;
    rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr pub_twist_;
    rclcpp::Service<applanix_msgs::srv::SetOrigin>::SharedPtr srv_set_origin_;
    rclcpp::Service<std_srvs::srv::Empty>::SharedPtr srv_reset_origin_;
};

}  // namespace compare_adapters
