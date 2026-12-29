#include <hypha/hypha.h>
#include <hypha/companions/node_state.h>

HYPHA_LOG_MODULE_INIT("lvx_client")

#include "applanix_driver_replay/lvx_client_replay_node.h"

#include "applanix_driver_ros/conversions.h"
#include "gsof_from_ros.hpp"

#include <rclcpp/time.hpp>

namespace applanix_driver_replay {

namespace {
namespace constraints = hypha::constraints;
}

// The parameters of the constructor of upstream's LvxClientRos, by their names and with their defaults; lvx_ip and port (the device) are
// not here.
LvxClientReplayNode::LvxClientReplayNode()
: parent_frame_id_(hypha::config().optional<std::string>("parent_frame", std::string("ned"))),
  child_frame_id_(hypha::config().optional<std::string>("child_frame", std::string("POS_REF"))),
  base_frame_id_(hypha::config().optional<std::string>("base_frame", std::string("base_link"))),
  gnss_ins_frame_id_(hypha::config().optional<std::string>("gnss_ins_frame_id", std::string("gnss_ins_link"))),
  publish_gsof_msgs_(hypha::config().optional<bool>("publish_gsof_msgs", true)),
  publish_ros_msgs_(hypha::config().optional<bool>("publish_ros_msgs", true)),
  publish_autoware_msgs_(hypha::config().optional<bool>("publish_autoware_msgs", true)),
  publish_twist_msgs_(hypha::config().optional<bool>("publish_twist_msgs", true)),
  enable_ned2enu_transform_(hypha::config().optional<bool>("enable_ned2enu_transform", true)),
  global_pose_(hypha::config().optional<bool>("global_pose", true)),
  publish_tf_(hypha::config().optional<bool>("publish_tf", true)),
  time_source_(util::toRosTimeSource(hypha::config().optional<std::string>("time_source", std::string("now"))))
{
}

void LvxClientReplayNode::setup(hypha::Node&)
{
    this->setTrigger(this->ins_solution_49);
}

// getRosTimestamp: "now" is the time of the step (the clock the bag is played on), the GPS times are upstream's conversions
hypha_msgs::RosTime LvxClientReplayNode::rosTimestamp(const applanix_driver::gsof::GpsTime& gps_time,
                                                     const hypha::CycleTime& time) const
{
    switch (time_source_) {
        case util::RosTimeSource::NOW:
            return time.stamp;
        case util::RosTimeSource::GPS_TIME_OF_WEEK:
            return applanix_driver_ros::toRosTimeOfTheWeek(gps_time);
        case util::RosTimeSource::GPS:
            return applanix_driver_ros::toRosTimeGpsEpoch(gps_time);
    }
    return time.stamp;
}

hypha::State LvxClientReplayNode::step(const hypha::CycleTime& time)
{
    serve();

    // saveGsof50Callback: the RMS in use is the last one; publishGsof50Callback sends it again
    if (ins_solution_rms_50.fresh()) {
        ins_solution_rms_ = applanix_driver_ros::fromRosMessage(*ins_solution_rms_50);
        if (publish_gsof_msgs_) {
            gsof_50.send(applanix_driver_ros::toRosMessage(*ins_solution_rms_));
        }
    }
    for (const applanix_msgs::NavigationSolutionGsof49& message : ins_solution_49.samples()) {
        onInsSolution(message, time);
    }
    return hypha::companions::stateOf(ins_solution_49, "INS solution");
}

// The callbacks of upstream for a GSOF 49, in the order upstream registers them: save, then the ROS messages (fix, odometry and its
// transform, IMU), the record again, the orientation of Autoware, the twist.
void LvxClientReplayNode::onInsSolution(const applanix_msgs::NavigationSolutionGsof49& message, const hypha::CycleTime& time)
{
    using namespace applanix_driver_ros;

    // saveGsof49Callback
    ins_solution_.emplace(fromRosMessage(message));
    if (!local_cartesian_) {
        const auto& lla = ins_solution_->lla;
        HYPHA_LOG_INFO("Initializing local cartesian plane to LLA: {:4.6f} {:4.6f} {:4.6f}", lla.latitude, lla.longitude, lla.altitude);
        local_cartesian_.emplace(lla.latitude, lla.longitude, lla.altitude, GeographicLib::Geocentric::WGS84());
    }

    if (publish_ros_msgs_) {
        // publishInsSolutionCallback
        sensor_msgs::NavSatFix nav_sat_fix = ins_solution_rms_ ? toNavSatFix(*ins_solution_, *ins_solution_rms_) : toNavSatFix(*ins_solution_);
        nav_sat_fix.header.frame_id = child_frame_id_;  // Our child frame is the sensor frame
        nav_sat_fix.header.stamp = rosTimestamp(ins_solution_->gps_time, time);
        navsat.send(nav_sat_fix);

        nav_msgs::Odometry odom =
            ins_solution_rms_ ? toOdometry(*ins_solution_, *local_cartesian_, *utm_, global_pose_, enable_ned2enu_transform_, *ins_solution_rms_)
                              : toOdometry(*ins_solution_, *local_cartesian_, *utm_, global_pose_, enable_ned2enu_transform_);
        odom.child_frame_id = child_frame_id_;
        odom.header.frame_id = parent_frame_id_;
        odom.header.stamp = nav_sat_fix.header.stamp;  // Don't reconvert gps time in case we are using ros time now
        odometry.send(odom);
        if (publish_tf_) {
            tf2_msgs::TFMessage transforms;
            transforms.transforms.push_back(toTransformStamped(odom.header, odom.child_frame_id, odom.pose.pose));
            tf.send(transforms);
        }

        // publishImuMsgCallback
        sensor_msgs::Imu imu_msg = ins_solution_rms_ ? toImuMsg(*ins_solution_, *ins_solution_rms_, enable_ned2enu_transform_)
                                                     : toImuMsg(*ins_solution_, enable_ned2enu_transform_);
        imu_msg.header.frame_id = base_frame_id_;
        imu_msg.header.stamp = rosTimestamp(ins_solution_->gps_time, time);
        imu.send(imu_msg);
    }
    if (publish_gsof_msgs_) {
        // publishGsof49Callback
        gsof_49.send(toRosMessage(*ins_solution_));
    }
    if (publish_autoware_msgs_) {
        // publishGnssInsOrientationCallback
        autoware_sensing_msgs::GnssInsOrientationStamped gnss_ins_orientation =
            ins_solution_rms_ ? toAutowareOrientationMsg(*ins_solution_, *ins_solution_rms_, enable_ned2enu_transform_)
                              : toAutowareOrientationMsg(*ins_solution_, enable_ned2enu_transform_);
        gnss_ins_orientation.header.frame_id = gnss_ins_frame_id_;
        gnss_ins_orientation.header.stamp = rosTimestamp(ins_solution_->gps_time, time);
        orientation.send(gnss_ins_orientation);
    }
    if (publish_twist_msgs_) {
        // publishGnssInsTwistCallback
        geometry_msgs::TwistWithCovarianceStamped gnss_ins_twist = toTwistMsg(*ins_solution_);
        gnss_ins_twist.header.frame_id = base_frame_id_;
        gnss_ins_twist.header.stamp = rosTimestamp(ins_solution_->gps_time, time);
        twist.send(gnss_ins_twist);
    }
}

// setOriginCallback, resetOriginCallback
void LvxClientReplayNode::serve()
{
    for (auto& request : set_origin.requests()) {
        if (local_cartesian_) {
            local_cartesian_->Reset((*request).latitude, (*request).longitude, (*request).altitude);
        } else {
            local_cartesian_.emplace((*request).latitude, (*request).longitude, (*request).altitude);
        }
        HYPHA_LOG_INFO("NED origin reset to Lat: {:f} Lon: {:f} Alt: {:f}", (*request).latitude, (*request).longitude, (*request).altitude);
        request.reply(applanix_msgs::SetOrigin::Response{});
    }
    for (auto& request : reset_origin.requests()) {
        local_cartesian_.reset();
        HYPHA_LOG_INFO("NED origin reset.");
        request.reply(std_srvs::Empty::Response{});
    }
}

}  // namespace applanix_driver_replay
