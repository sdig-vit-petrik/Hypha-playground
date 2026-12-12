#include "compare_adapters/lvx_replay_node.hpp"

#include <rclcpp_components/register_node_macro.hpp>

#include "applanix_driver_ros/conversions.h"
#include "gsof_from_ros.hpp"

namespace compare_adapters {

namespace {

// A publisher of the topic, none where the topic is empty (the output is off)
template <typename Message>
typename rclcpp::Publisher<Message>::SharedPtr advertise(rclcpp::Node& node, const std::string& topic)
{
    return topic.empty() ? nullptr : node.create_publisher<Message>(topic, 10);
}

template <typename Publisher, typename Message>
void publish(const Publisher& publisher, const Message& message)
{
    if (publisher) {
        publisher->publish(message);
    }
}

}  // namespace

// The parameters of the constructor of upstream's LvxClientRos, by their names; the defaults are those of
// systems/autoware/config/lvx_client.toml (which includes ports/applanix_driver/config/applanix_lvx_client_replay.toml). lvx_ip and port (the
// device) are not here. The topics are upstream's, as the Hypha config names them.
LvxReplayNode::LvxReplayNode(const rclcpp::NodeOptions& options) : rclcpp::Node("lvx_client", options)
{
    parent_frame_id_ = declare_parameter("parent_frame", std::string("ned"));
    child_frame_id_ = declare_parameter("child_frame", std::string("gnss_ins_link"));
    base_frame_id_ = declare_parameter("base_frame", std::string("base_link"));
    gnss_ins_frame_id_ = declare_parameter("gnss_ins_frame_id", std::string("gnss_ins_link"));
    publish_gsof_msgs_ = declare_parameter("publish_gsof_msgs", false);
    publish_ros_msgs_ = declare_parameter("publish_ros_msgs", true);
    publish_autoware_msgs_ = declare_parameter("publish_autoware_msgs", true);
    publish_twist_msgs_ = declare_parameter("publish_twist_msgs", true);
    enable_ned2enu_transform_ = declare_parameter("enable_ned2enu_transform", true);
    global_pose_ = declare_parameter("global_pose", true);
    publish_tf_ = declare_parameter("publish_tf", false);
    time_source_ = util::toRosTimeSource(declare_parameter("time_source", std::string("now")));

    const auto input_gsof_49 = declare_parameter("input_gsof_49_topic", std::string("/lvx_client/gsof/ins_solution_49"));
    const auto input_gsof_50 = declare_parameter("input_gsof_50_topic", std::string("/lvx_client/gsof/ins_solution_rms_50"));
    const auto navsat_topic = declare_parameter("navsat_topic", std::string("/applanix/lvx_client/gnss/fix"));
    const auto odom_topic = declare_parameter("odom_topic", std::string());
    const auto imu_topic = declare_parameter("imu_topic", std::string());
    const auto orientation_topic = declare_parameter("orientation_topic", std::string("/applanix/lvx_client/autoware_orientation"));
    const auto twist_topic = declare_parameter("twist_topic", std::string("/applanix/lvx_client/twist_with_covariance"));
    const auto gsof_49_topic = declare_parameter("gsof_49_topic", std::string());
    const auto gsof_50_topic = declare_parameter("gsof_50_topic", std::string());
    const auto tf_topic = declare_parameter("tf_topic", std::string());

    pub_navsat_ = advertise<sensor_msgs::msg::NavSatFix>(*this, navsat_topic);
    pub_odom_ = advertise<nav_msgs::msg::Odometry>(*this, odom_topic);
    pub_imu_ = advertise<sensor_msgs::msg::Imu>(*this, imu_topic);
    pub_orientation_ = advertise<autoware_sensing_msgs::msg::GnssInsOrientationStamped>(*this, orientation_topic);
    pub_twist_ = advertise<geometry_msgs::msg::TwistWithCovarianceStamped>(*this, twist_topic);
    pub_gsof_49_ = advertise<applanix_msgs::msg::NavigationSolutionGsof49>(*this, gsof_49_topic);
    pub_gsof_50_ = advertise<applanix_msgs::msg::NavigationPerformanceGsof50>(*this, gsof_50_topic);
    pub_tf_ = advertise<tf2_msgs::msg::TFMessage>(*this, tf_topic);

    // The records as a bag holds them; the RMS (5 Hz) is optional, the last one is in use.
    // Reliable, with keep_last(100): the last 100 records of each topic are kept, which is enough for the bag's rates (it is not a guarantee that no
    // record is lost, as an unbounded queue would be; Hypha's per-step queues have their own depth). The player's offered QoS for these topics must be reliable (rosbag2 offers the recorded
    // one, normally reliable); a best-effort offer would not match.
    const auto qos = rclcpp::QoS(100).reliable();
    sub_gsof_49_ = create_subscription<applanix_msgs::msg::NavigationSolutionGsof49>(
        input_gsof_49, qos, [this](const applanix_msgs::msg::NavigationSolutionGsof49& message) { onGsof49(message); });
    sub_gsof_50_ = create_subscription<applanix_msgs::msg::NavigationPerformanceGsof50>(
        input_gsof_50, qos, [this](const applanix_msgs::msg::NavigationPerformanceGsof50& message) { onGsof50(message); });

    // setOriginCallback, resetOriginCallback (upstream's names)
    srv_set_origin_ = create_service<applanix_msgs::srv::SetOrigin>(
        "/lvx_client/set_origin",
        [this](const applanix_msgs::srv::SetOrigin::Request::SharedPtr request, applanix_msgs::srv::SetOrigin::Response::SharedPtr) {
            if (local_cartesian_) {
                local_cartesian_->Reset(request->latitude, request->longitude, request->altitude);
            } else {
                local_cartesian_.emplace(request->latitude, request->longitude, request->altitude);
            }
            RCLCPP_INFO(get_logger(), "NED origin reset to Lat: %f Lon: %f Alt: %f", request->latitude, request->longitude,
                        request->altitude);
        });
    srv_reset_origin_ = create_service<std_srvs::srv::Empty>(
        "/lvx_client/reset_origin", [this](const std_srvs::srv::Empty::Request::SharedPtr, std_srvs::srv::Empty::Response::SharedPtr) {
            local_cartesian_.reset();
            RCLCPP_INFO(get_logger(), "NED origin reset.");
        });
}

// getRosTimestamp: "now" is the clock of the node (the clock the bag is played on with use_sim_time), the GPS times are upstream's conversions
rclcpp::Time LvxReplayNode::rosTimestamp(const applanix_driver::gsof::GpsTime& gps_time)
{
    switch (time_source_) {
        case util::RosTimeSource::NOW:
            return get_clock()->now();
        case util::RosTimeSource::GPS_TIME_OF_WEEK:
            return applanix_driver_ros::toRosTimeOfTheWeek(gps_time);
        case util::RosTimeSource::GPS:
            return applanix_driver_ros::toRosTimeGpsEpoch(gps_time);
    }
    return get_clock()->now();
}

// saveGsof50Callback: the RMS in use is the last one; publishGsof50Callback sends it again
void LvxReplayNode::onGsof50(const applanix_msgs::msg::NavigationPerformanceGsof50& message)
{
    ins_solution_rms_ = applanix_driver_ros::fromRosMessage(message);
    if (publish_gsof_msgs_) {
        publish(pub_gsof_50_, applanix_driver_ros::toRosMessage(*ins_solution_rms_));
    }
}

// The callbacks of upstream for a GSOF 49, in the order upstream registers them: save, then the ROS messages (fix, odometry and its
// transform, IMU), the record again, the orientation of Autoware, the twist.
void LvxReplayNode::onGsof49(const applanix_msgs::msg::NavigationSolutionGsof49& message)
{
    using namespace applanix_driver_ros;

    // saveGsof49Callback
    ins_solution_.emplace(fromRosMessage(message));
    if (!local_cartesian_) {
        const auto& lla = ins_solution_->lla;
        RCLCPP_INFO(get_logger(), "Initializing local cartesian plane to LLA: %4.6f %4.6f %4.6f", lla.latitude, lla.longitude, lla.altitude);
        local_cartesian_.emplace(lla.latitude, lla.longitude, lla.altitude, GeographicLib::Geocentric::WGS84());
    }

    if (publish_ros_msgs_) {
        // publishInsSolutionCallback
        sensor_msgs::msg::NavSatFix nav_sat_fix = ins_solution_rms_ ? toNavSatFix(*ins_solution_, *ins_solution_rms_) : toNavSatFix(*ins_solution_);
        nav_sat_fix.header.frame_id = child_frame_id_;  // Our child frame is the sensor frame
        nav_sat_fix.header.stamp = rosTimestamp(ins_solution_->gps_time);
        publish(pub_navsat_, nav_sat_fix);

        nav_msgs::msg::Odometry odom =
            ins_solution_rms_ ? toOdometry(*ins_solution_, *local_cartesian_, *utm_, global_pose_, enable_ned2enu_transform_, *ins_solution_rms_)
                              : toOdometry(*ins_solution_, *local_cartesian_, *utm_, global_pose_, enable_ned2enu_transform_);
        odom.child_frame_id = child_frame_id_;
        odom.header.frame_id = parent_frame_id_;
        odom.header.stamp = nav_sat_fix.header.stamp;  // Don't reconvert gps time in case we are using ros time now
        publish(pub_odom_, odom);
        if (publish_tf_) {
            tf2_msgs::msg::TFMessage transforms;
            transforms.transforms.push_back(toTransformStamped(odom.header, odom.child_frame_id, odom.pose.pose));
            publish(pub_tf_, transforms);
        }

        // publishImuMsgCallback
        sensor_msgs::msg::Imu imu_msg = ins_solution_rms_ ? toImuMsg(*ins_solution_, *ins_solution_rms_, enable_ned2enu_transform_)
                                                          : toImuMsg(*ins_solution_, enable_ned2enu_transform_);
        imu_msg.header.frame_id = base_frame_id_;
        imu_msg.header.stamp = rosTimestamp(ins_solution_->gps_time);
        publish(pub_imu_, imu_msg);
    }
    if (publish_gsof_msgs_) {
        // publishGsof49Callback
        publish(pub_gsof_49_, toRosMessage(*ins_solution_));
    }
    if (publish_autoware_msgs_) {
        // publishGnssInsOrientationCallback
        autoware_sensing_msgs::msg::GnssInsOrientationStamped gnss_ins_orientation =
            ins_solution_rms_ ? toAutowareOrientationMsg(*ins_solution_, *ins_solution_rms_, enable_ned2enu_transform_)
                              : toAutowareOrientationMsg(*ins_solution_, enable_ned2enu_transform_);
        gnss_ins_orientation.header.frame_id = gnss_ins_frame_id_;
        gnss_ins_orientation.header.stamp = rosTimestamp(ins_solution_->gps_time);
        publish(pub_orientation_, gnss_ins_orientation);
    }
    if (publish_twist_msgs_) {
        // publishGnssInsTwistCallback
        geometry_msgs::msg::TwistWithCovarianceStamped gnss_ins_twist = toTwistMsg(*ins_solution_);
        gnss_ins_twist.header.frame_id = base_frame_id_;
        gnss_ins_twist.header.stamp = rosTimestamp(ins_solution_->gps_time);
        publish(pub_twist_, gnss_ins_twist);
    }
}

}  // namespace compare_adapters

RCLCPP_COMPONENTS_REGISTER_NODE(compare_adapters::LvxReplayNode)
