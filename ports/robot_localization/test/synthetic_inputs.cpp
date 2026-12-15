// The synthetic inputs of the performance run: an odometry (/perf/odom, 50 Hz) and an IMU (/perf/imu, 100 Hz),
// stamped when sent, for N seconds: a robot driving a circle at 1 m/s and 0.1 rad/s.
// usage: ekf_synthetic_inputs <seconds> [odom_hz] [imu_hz]
#include <hypha/hypha.h>
#include <hypha/testing/bus.h>
#include <hypha/message_stamp.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
using namespace hypha::literals;
using clk = std::chrono::steady_clock;
int main(int argc, char** argv)
{
    const double seconds = argc > 1 ? std::atof(argv[1]) : 10.0;
    const double odomHz = argc > 2 ? std::atof(argv[2]) : 50.0;
    const double imuHz = argc > 3 ? std::atof(argv[3]) : 100.0;
    hypha::testing::Bus node("ekf_synthetic_inputs");
    auto odomPub = node.advertise<nav_msgs::Odometry>(hypha::Topic{"/perf/odom"});
    auto imuPub = node.advertise<sensor_msgs::Imu>(hypha::Topic{"/perf/imu"});
    const auto start = clk::now();
    auto odomDue = start, imuDue = start;
    const auto odomPeriod = std::chrono::duration_cast<clk::duration>(std::chrono::duration<double>(1.0 / odomHz));
    const auto imuPeriod = std::chrono::duration_cast<clk::duration>(std::chrono::duration<double>(1.0 / imuHz));
    unsigned long sentOdom = 0, sentImu = 0, refused = 0;
    while (std::chrono::duration<double>(clk::now() - start).count() < seconds) {
        const auto now = clk::now();
        const double t = std::chrono::duration<double>(now - start).count();
        if (now >= odomDue) {
            nav_msgs::Odometry odom;
            odom.header.stamp = hypha::toRosTime(hypha::now());
            odom.header.frame_id = "odom";
            odom.child_frame_id = "base_link";
            odom.pose.pose.position.x = t;
            odom.pose.pose.orientation.w = 1;
            odom.twist.twist.linear.x = 1.0;
            odom.twist.twist.angular.z = 0.1;
            for (size_t i = 0; i < 36; i += 7) { odom.pose.covariance[i] = 1e-3; odom.twist.covariance[i] = 1e-3; }
            if (odomPub.publish(odom)) { ++sentOdom; } else { ++refused; }
            odomDue += odomPeriod;
        }
        if (now >= imuDue) {
            sensor_msgs::Imu imu;
            imu.header.stamp = hypha::toRosTime(hypha::now());
            imu.header.frame_id = "base_link";
            imu.orientation.z = std::sin(0.05 * t);
            imu.orientation.w = std::cos(0.05 * t);
            imu.angular_velocity.z = 0.1;
            for (size_t i = 0; i < 9; i += 4) { imu.orientation_covariance[i] = 1e-3; imu.angular_velocity_covariance[i] = 1e-3; imu.linear_acceleration_covariance[i] = 1e-2; }
            if (imuPub.publish(imu)) { ++sentImu; } else { ++refused; }
            imuDue += imuPeriod;
        }
        if (!node.runFor(500_us).ok()) { return 1; }
    }
    std::printf("probe: odom %lu imu %lu refused %lu in %.2f s\n", sentOdom, sentImu, refused, seconds);
    return 0;
}
