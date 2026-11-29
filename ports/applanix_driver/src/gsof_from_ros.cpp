#include "gsof_from_ros.hpp"

namespace applanix_driver_ros {

namespace {

template <typename Ned>
void fromNed(const applanix_msgs::msg::NED& ros_ned, Ned& ned)
{
    ned.north = ros_ned.north;
    ned.east = ros_ned.east;
    ned.down = ros_ned.down;
}

}  // namespace

applanix_driver::gsof::GpsTime fromRosMessage(const applanix_msgs::msg::GpsTimeGsof& gps_time)
{
    applanix_driver::gsof::GpsTime out{};
    out.time_msec = gps_time.time;
    out.week = gps_time.week;
    return out;
}

applanix_driver::gsof::Status fromRosMessage(const applanix_msgs::msg::StatusGsof& status)
{
    applanix_driver::gsof::Status out{};
    out.gnss = status.gnss;
    out.imu_alignment = status.imu_alignment;
    return out;
}

applanix_driver::gsof::InsSolution fromRosMessage(const applanix_msgs::msg::NavigationSolutionGsof49& sol)
{
    applanix_driver::gsof::InsSolution ins_solution{};
    ins_solution.gps_time = fromRosMessage(sol.gps_time);
    ins_solution.status = fromRosMessage(sol.status);
    ins_solution.lla.latitude = sol.lla.latitude;
    ins_solution.lla.longitude = sol.lla.longitude;
    ins_solution.lla.altitude = sol.lla.altitude;
    fromNed(sol.velocity, ins_solution.velocity);
    ins_solution.total_speed = sol.total_speed;
    ins_solution.attitude.roll = sol.roll;
    ins_solution.attitude.pitch = sol.pitch;
    ins_solution.attitude.heading = sol.heading;
    ins_solution.track_angle = sol.track_angle;
    ins_solution.angular_rate.roll = sol.ang_rate_long;
    ins_solution.angular_rate.pitch = sol.ang_rate_trans;
    ins_solution.angular_rate.heading = sol.ang_rate_down;
    ins_solution.acceleration.x = sol.acc_long;
    ins_solution.acceleration.y = sol.acc_trans;
    ins_solution.acceleration.z = sol.acc_down;
    return ins_solution;
}

applanix_driver::gsof::InsSolutionRms fromRosMessage(const applanix_msgs::msg::NavigationPerformanceGsof50& rms)
{
    applanix_driver::gsof::InsSolutionRms ins_solution_rms{};
    ins_solution_rms.gps_time = fromRosMessage(rms.gps_time);
    ins_solution_rms.status = fromRosMessage(rms.status);
    fromNed(rms.pos_rms_error, ins_solution_rms.position_rms);
    fromNed(rms.vel_rms_error, ins_solution_rms.velocity_rms);
    ins_solution_rms.attitude_rms.roll = rms.attitude_rms_error_roll;
    ins_solution_rms.attitude_rms.pitch = rms.attitude_rms_error_pitch;
    ins_solution_rms.attitude_rms.heading = rms.attitude_rms_error_heading;
    return ins_solution_rms;
}

}  // namespace applanix_driver_ros
