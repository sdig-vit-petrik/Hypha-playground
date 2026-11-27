// The tests of test_ekf_localization_node_interfaces.cpp of upstream, as steps of the node without a
// bus: each input moves the estimate in the configured dimensions and no others. The values, the
// rates and the expectations are those of the upstream tests; the rostest harness is replaced by
// EkfRig, which publishes at the same rates on a simulated clock and resets through the set_pose
// input (the upstream test called the set_pose service, which is not ported).

#include "ekf_step_fixture.h"

#include <cmath>

namespace {

using namespace ekf_test;

constexpr int64_t kPeriod50Hz = kSecond / 50;
constexpr int64_t kPeriod20Hz = kSecond / 20;

class InterfacesTest : public ::testing::Test
{
  protected:
    EkfRig rig{EKF_TEST_CONFIG};
};

nav_msgs::Odometry odomWithPosition(double x, double y, double z)
{
    nav_msgs::Odometry odom;
    odom.pose.pose.position.x = x;
    odom.pose.pose.position.y = y;
    odom.pose.pose.position.z = z;
    odom.pose.pose.orientation.w = 1;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    return odom;
}

}  // namespace

TEST_F(InterfacesTest, OdomPoseBasicIO)
{
    nav_msgs::Odometry odom;
    odom.pose.pose.position.x = 20.0;
    odom.pose.pose.position.y = 10.0;
    odom.pose.pose.position.z = -40.0;

    odom.pose.covariance[0] = 2.0;
    odom.pose.covariance[7] = 2.0;
    odom.pose.covariance[14] = 2.0;

    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";

    this->rig.publish(this->rig.node->odom_inputs[0].port, kPeriod50Hz, [odom](int64_t stamp) mutable {
        odom.header.stamp = stampAt(stamp);
        return odom;
    });
    this->rig.run(50 * kPeriod50Hz);

    // Now check the values from the callback
    const nav_msgs::Odometry& filtered = this->rig.filtered;
    EXPECT_LT(::fabs(filtered.pose.pose.position.x - odom.pose.pose.position.x), 0.01);
    EXPECT_LT(::fabs(filtered.pose.pose.position.y), 0.01);  // Configuration for this variable for this sensor is false
    EXPECT_LT(::fabs(filtered.pose.pose.position.z - odom.pose.pose.position.z), 0.01);

    EXPECT_LT(filtered.pose.covariance[0], 0.5);
    EXPECT_LT(filtered.pose.covariance[7], 0.25);  // Configuration for this variable for this sensor is false
    EXPECT_LT(filtered.pose.covariance[14], 0.5);

    this->rig.resetFilter();
}

TEST_F(InterfacesTest, OdomTwistBasicIO)
{
    nav_msgs::Odometry odom;
    odom.twist.twist.linear.x = 5.0;
    odom.twist.twist.linear.y = 0.0;
    odom.twist.twist.linear.z = 0.0;
    odom.twist.twist.angular.x = 0.0;
    odom.twist.twist.angular.y = 0.0;
    odom.twist.twist.angular.z = 0.0;

    for (size_t ind = 0; ind < 36; ind += 7) {
        odom.twist.covariance[ind] = 1e-6;
    }

    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";

    // The source reads the message the test changes between the phases.
    auto source = [&odom](int64_t stamp) {
        nav_msgs::Odometry sample = odom;
        sample.header.stamp = stampAt(stamp);
        return sample;
    };
    hypha::Arrivals<nav_msgs::Odometry>& port = this->rig.node->odom_inputs[2].port;
    const nav_msgs::Odometry& filtered = this->rig.filtered;

    this->rig.publish(port, kPeriod20Hz, source);
    this->rig.run(400 * kPeriod20Hz);

    EXPECT_LT(::fabs(filtered.twist.twist.linear.x - odom.twist.twist.linear.x), 0.1);
    EXPECT_LT(::fabs(filtered.pose.pose.position.x - 100.0), 2.0);

    this->rig.resetFilter();

    odom.twist.twist.linear.x = 0.0;
    odom.twist.twist.linear.y = 5.0;

    this->rig.publish(port, kPeriod20Hz, source);
    this->rig.run(200 * kPeriod20Hz);

    EXPECT_LT(::fabs(filtered.twist.twist.linear.y - odom.twist.twist.linear.y), 0.1);
    EXPECT_LT(::fabs(filtered.pose.pose.position.y - 50.0), 1.0);

    this->rig.resetFilter();

    odom.twist.twist.linear.y = 0.0;
    odom.twist.twist.linear.z = 5.0;

    this->rig.publish(port, kPeriod20Hz, source);
    this->rig.run(100 * kPeriod20Hz);

    EXPECT_LT(::fabs(filtered.twist.twist.linear.z - odom.twist.twist.linear.z), 0.1);
    EXPECT_LT(::fabs(filtered.pose.pose.position.z - 25.0), 1.0);

    this->rig.resetFilter();

    odom.twist.twist.linear.z = 0.0;
    odom.twist.twist.linear.x = 1.0;
    odom.twist.twist.angular.z = (M_PI / 2) / (100.0 * 0.05);

    this->rig.publish(port, kPeriod20Hz, source);
    this->rig.run(100 * kPeriod20Hz);

    EXPECT_LT(::fabs(filtered.twist.twist.linear.x - odom.twist.twist.linear.x), 0.1);
    EXPECT_LT(::fabs(filtered.twist.twist.angular.z - odom.twist.twist.angular.z), 0.1);
    EXPECT_LT(::fabs(filtered.pose.pose.position.x - filtered.pose.pose.position.y), 0.5);

    this->rig.resetFilter();

    odom.twist.twist.linear.x = 0.0;
    odom.twist.twist.angular.z = 0.0;
    odom.twist.twist.angular.x = -(M_PI / 2) / (100.0 * 0.05);

    // First, roll the vehicle on its side
    this->rig.publish(port, kPeriod20Hz, source);
    this->rig.run(100 * kPeriod20Hz);

    odom.twist.twist.angular.x = 0.0;
    odom.twist.twist.angular.y = (M_PI / 2) / (100.0 * 0.05);

    // Now, pitch it down (positive pitch velocity in vehicle frame)
    this->rig.run(100 * kPeriod20Hz);

    odom.twist.twist.angular.y = 0.0;
    odom.twist.twist.linear.x = 3.0;

    // We should now be on our side and facing -Y. Move forward in
    // the vehicle frame X direction, and make sure Y decreases in
    // the world frame.
    this->rig.run(100 * kPeriod20Hz);

    EXPECT_LT(::fabs(filtered.twist.twist.linear.x - odom.twist.twist.linear.x), 0.1);
    EXPECT_LT(::fabs(filtered.pose.pose.position.y + 15), 1.0);

    this->rig.resetFilter();
}

TEST_F(InterfacesTest, PoseBasicIO)
{
    geometry_msgs::PoseWithCovarianceStamped pose;
    pose.pose.pose.position.x = 20.0;
    pose.pose.pose.position.y = 10.0;
    pose.pose.pose.position.z = -40.0;
    pose.pose.pose.orientation.x = 0;
    pose.pose.pose.orientation.y = 0;
    pose.pose.pose.orientation.z = 0;
    pose.pose.pose.orientation.w = 1;

    for (size_t ind = 0; ind < 36; ind += 7) {
        pose.pose.covariance[ind] = 1e-6;
    }

    pose.header.frame_id = "odom";

    this->rig.publish(this->rig.node->pose_inputs[0].port, kPeriod50Hz, [pose](int64_t stamp) mutable {
        pose.header.stamp = stampAt(stamp);
        return pose;
    });
    this->rig.run(50 * kPeriod50Hz);

    const nav_msgs::Odometry& filtered = this->rig.filtered;
    EXPECT_LT(::fabs(filtered.pose.pose.position.x - pose.pose.pose.position.x), 0.1);
    EXPECT_LT(::fabs(filtered.pose.pose.position.y), 0.1);  // Configuration for this variable for this sensor is false
    EXPECT_LT(::fabs(filtered.pose.pose.position.z - pose.pose.pose.position.z), 0.1);

    EXPECT_LT(filtered.pose.covariance[0], 0.5);
    EXPECT_LT(filtered.pose.covariance[7], 0.25);  // Configuration for this variable for this sensor is false
    EXPECT_LT(filtered.pose.covariance[14], 0.5);

    this->rig.resetFilter();
}

TEST_F(InterfacesTest, TwistBasicIO)
{
    geometry_msgs::TwistWithCovarianceStamped twist;
    twist.twist.twist.linear.x = 5.0;
    twist.twist.twist.linear.y = 0;
    twist.twist.twist.linear.z = 0;
    twist.twist.twist.angular.x = 0;
    twist.twist.twist.angular.y = 0;
    twist.twist.twist.angular.z = 0;

    for (size_t ind = 0; ind < 36; ind += 7) {
        twist.twist.covariance[ind] = 1e-6;
    }

    twist.header.frame_id = "base_link";

    auto source = [&twist](int64_t stamp) {
        geometry_msgs::TwistWithCovarianceStamped sample = twist;
        sample.header.stamp = stampAt(stamp);
        return sample;
    };
    hypha::Arrivals<geometry_msgs::TwistWithCovarianceStamped>& port = this->rig.node->twist_inputs[0].port;
    const nav_msgs::Odometry& filtered = this->rig.filtered;

    this->rig.publish(port, kPeriod20Hz, source);
    this->rig.run(400 * kPeriod20Hz);

    EXPECT_LT(::fabs(filtered.twist.twist.linear.x - twist.twist.twist.linear.x), 0.1);
    EXPECT_LT(::fabs(filtered.pose.pose.position.x - 100.0), 2.0);

    this->rig.resetFilter();

    twist.twist.twist.linear.x = 0.0;
    twist.twist.twist.linear.y = 5.0;

    this->rig.publish(port, kPeriod20Hz, source);
    this->rig.run(200 * kPeriod20Hz);

    EXPECT_LT(::fabs(filtered.twist.twist.linear.y - twist.twist.twist.linear.y), 0.1);
    EXPECT_LT(::fabs(filtered.pose.pose.position.y - 50.0), 1.0);

    this->rig.resetFilter();

    twist.twist.twist.linear.y = 0.0;
    twist.twist.twist.linear.z = 5.0;

    this->rig.publish(port, kPeriod20Hz, source);
    this->rig.run(100 * kPeriod20Hz);

    EXPECT_LT(::fabs(filtered.twist.twist.linear.z - twist.twist.twist.linear.z), 0.1);
    EXPECT_LT(::fabs(filtered.pose.pose.position.z - 25.0), 1.0);

    this->rig.resetFilter();

    twist.twist.twist.linear.z = 0.0;
    twist.twist.twist.linear.x = 1.0;
    twist.twist.twist.angular.z = (M_PI / 2) / (100.0 * 0.05);

    this->rig.publish(port, kPeriod20Hz, source);
    this->rig.run(100 * kPeriod20Hz);

    EXPECT_LT(::fabs(filtered.twist.twist.linear.x - twist.twist.twist.linear.x), 0.1);
    EXPECT_LT(::fabs(filtered.twist.twist.angular.z - twist.twist.twist.angular.z), 0.1);
    EXPECT_LT(::fabs(filtered.pose.pose.position.x - filtered.pose.pose.position.y), 0.5);

    this->rig.resetFilter();

    twist.twist.twist.linear.x = 0.0;
    twist.twist.twist.angular.z = 0.0;
    twist.twist.twist.angular.x = -(M_PI / 2) / (100.0 * 0.05);

    // First, roll the vehicle on its side
    this->rig.publish(port, kPeriod20Hz, source);
    this->rig.run(100 * kPeriod20Hz);

    twist.twist.twist.angular.x = 0.0;
    twist.twist.twist.angular.y = (M_PI / 2) / (100.0 * 0.05);

    // Now, pitch it down (positive pitch velocity in vehicle frame)
    this->rig.run(100 * kPeriod20Hz);

    twist.twist.twist.angular.y = 0.0;
    twist.twist.twist.linear.x = 3.0;

    // We should now be on our side and facing -Y. Move forward in
    // the vehicle frame X direction, and make sure Y decreases in
    // the world frame.
    this->rig.run(100 * kPeriod20Hz);

    EXPECT_LT(::fabs(filtered.twist.twist.linear.x - twist.twist.twist.linear.x), 0.1);
    EXPECT_LT(::fabs(filtered.pose.pose.position.y + 15), 1.0);

    this->rig.resetFilter();
}

TEST_F(InterfacesTest, ImuPoseBasicIO)
{
    sensor_msgs::Imu imu;
    tf2::Quaternion quat;
    quat.setRPY(M_PI / 4, -M_PI / 4, M_PI / 2);
    imu.orientation = tf2::toMsg(quat);

    for (size_t ind = 0; ind < 9; ind += 4) {
        imu.orientation_covariance[ind] = 1e-6;
    }

    imu.header.frame_id = "base_link";

    hypha::Arrivals<sensor_msgs::Imu>& port = this->rig.node->imu_inputs[0].port;
    const nav_msgs::Odometry& filtered = this->rig.filtered;

    this->rig.publish(port, kPeriod50Hz, [imu](int64_t stamp) mutable {
        imu.header.stamp = stampAt(stamp);
        return imu;
    });
    this->rig.run(50 * kPeriod50Hz);

    // Now check the values from the callback
    const Rpy rpy = rpyOf(filtered.pose.pose.orientation);
    EXPECT_LT(::fabs(rpy.roll - M_PI / 4), 0.1);
    EXPECT_LT(::fabs(rpy.pitch + M_PI / 4), 0.1);
    EXPECT_LT(::fabs(rpy.yaw - M_PI / 2), 0.1);

    EXPECT_LT(filtered.pose.covariance[21], 0.5);
    EXPECT_LT(filtered.pose.covariance[28], 0.25);
    EXPECT_LT(filtered.pose.covariance[35], 0.5);

    this->rig.resetFilter();

    // Test to see if the orientation data is ignored when we set the
    // first covariance value to -1
    sensor_msgs::Imu imuIgnore;
    imuIgnore.orientation.x = 0.1;
    imuIgnore.orientation.y = 0.2;
    imuIgnore.orientation.z = 0.3;
    imuIgnore.orientation.w = 0.4;
    imuIgnore.orientation_covariance[0] = -1;

    this->rig.publish(port, kPeriod50Hz, [imuIgnore](int64_t stamp) mutable {
        imuIgnore.header.stamp = stampAt(stamp);
        return imuIgnore;
    });
    this->rig.run(50 * kPeriod50Hz);

    const Rpy ignored = rpyOf(filtered.pose.pose.orientation);
    EXPECT_LT(::fabs(ignored.roll), 1e-3);
    EXPECT_LT(::fabs(ignored.pitch), 1e-3);
    EXPECT_LT(::fabs(ignored.yaw), 1e-3);

    this->rig.resetFilter();
}

TEST_F(InterfacesTest, ImuTwistBasicIO)
{
    sensor_msgs::Imu imu;
    imu.angular_velocity.x = (M_PI / 2.0);

    for (size_t ind = 0; ind < 9; ind += 4) {
        imu.angular_velocity_covariance[ind] = 1e-6;
    }

    imu.header.frame_id = "base_link";

    auto source = [&imu](int64_t stamp) {
        sensor_msgs::Imu sample = imu;
        sample.header.stamp = stampAt(stamp);
        return sample;
    };
    hypha::Arrivals<sensor_msgs::Imu>& port = this->rig.node->imu_inputs[1].port;
    const nav_msgs::Odometry& filtered = this->rig.filtered;

    this->rig.publish(port, kPeriod50Hz, source);
    this->rig.run(50 * kPeriod50Hz);

    // Now check the values from the callback
    Rpy rpy = rpyOf(filtered.pose.pose.orientation);
    // Tolerances may seem loose, but the initial state covariances
    // are tiny, so the filter is sluggish to accept velocity data
    EXPECT_LT(::fabs(rpy.roll - M_PI / 2.0), 0.7);
    EXPECT_LT(::fabs(rpy.pitch), 0.1);
    EXPECT_LT(::fabs(rpy.yaw), 0.1);

    EXPECT_LT(filtered.twist.covariance[21], 1e-3);
    EXPECT_LT(filtered.pose.covariance[21], 0.1);

    this->rig.resetFilter();

    imu.angular_velocity.x = 0.0;
    imu.angular_velocity.y = -(M_PI / 2.0);

    this->rig.publish(port, kPeriod50Hz, source);
    this->rig.run(50 * kPeriod50Hz);

    // Now check the values from the callback
    rpy = rpyOf(filtered.pose.pose.orientation);
    EXPECT_LT(::fabs(rpy.roll), 0.1);
    EXPECT_LT(::fabs(rpy.pitch + M_PI / 2.0), 0.7);
    EXPECT_LT(::fabs(rpy.yaw), 0.1);

    EXPECT_LT(filtered.twist.covariance[28], 1e-3);
    EXPECT_LT(filtered.pose.covariance[28], 0.1);

    this->rig.resetFilter();

    imu.angular_velocity.y = 0;
    imu.angular_velocity.z = M_PI / 4.0;

    this->rig.publish(port, kPeriod50Hz, source);
    this->rig.run(50 * kPeriod50Hz);

    // Now check the values from the callback
    rpy = rpyOf(filtered.pose.pose.orientation);
    EXPECT_LT(::fabs(rpy.roll), 0.1);
    EXPECT_LT(::fabs(rpy.pitch), 0.1);
    EXPECT_LT(::fabs(rpy.yaw - M_PI / 4.0), 0.7);

    EXPECT_LT(filtered.twist.covariance[35], 1e-3);
    EXPECT_LT(filtered.pose.covariance[35], 0.1);

    this->rig.resetFilter();

    // Test to see if the angular velocity data is ignored when we set the
    // first covariance value to -1
    sensor_msgs::Imu imuIgnore;
    imuIgnore.angular_velocity.x = 100;
    imuIgnore.angular_velocity.y = 100;
    imuIgnore.angular_velocity.z = 100;
    imuIgnore.angular_velocity_covariance[0] = -1;

    this->rig.publish(port, kPeriod50Hz, [imuIgnore](int64_t stamp) mutable {
        imuIgnore.header.stamp = stampAt(stamp);
        return imuIgnore;
    });
    this->rig.run(50 * kPeriod50Hz);

    rpy = rpyOf(filtered.pose.pose.orientation);
    EXPECT_LT(::fabs(rpy.roll), 1e-3);
    EXPECT_LT(::fabs(rpy.pitch), 1e-3);
    EXPECT_LT(::fabs(rpy.yaw), 1e-3);

    this->rig.resetFilter();
}

TEST_F(InterfacesTest, ImuAccBasicIO)
{
    sensor_msgs::Imu imu;
    imu.header.frame_id = "base_link";
    imu.linear_acceleration_covariance[0] = 1e-6;
    imu.linear_acceleration_covariance[4] = 1e-6;
    imu.linear_acceleration_covariance[8] = 1e-6;
    imu.linear_acceleration.x = 1;
    imu.linear_acceleration.y = -1;
    imu.linear_acceleration.z = 1;

    auto source = [&imu](int64_t stamp) {
        sensor_msgs::Imu sample = imu;
        sample.header.stamp = stampAt(stamp);
        return sample;
    };
    hypha::Arrivals<sensor_msgs::Imu>& port = this->rig.node->imu_inputs[2].port;
    const nav_msgs::Odometry& filtered = this->rig.filtered;

    // Move with constant acceleration for 1 second,
    // then check our velocity.
    this->rig.publish(port, kPeriod50Hz, source);
    this->rig.run(50 * kPeriod50Hz);

    EXPECT_LT(::fabs(filtered.twist.twist.linear.x - 1.0), 0.4);
    EXPECT_LT(::fabs(filtered.twist.twist.linear.y + 1.0), 0.4);
    EXPECT_LT(::fabs(filtered.twist.twist.linear.z - 1.0), 0.4);

    imu.linear_acceleration.x = 0.0;
    imu.linear_acceleration.y = 0.0;
    imu.linear_acceleration.z = 0.0;

    // Now move for another second, and see where we
    // end up
    this->rig.run(50 * kPeriod50Hz);

    EXPECT_LT(::fabs(filtered.pose.pose.position.x - 1.2), 0.4);
    EXPECT_LT(::fabs(filtered.pose.pose.position.y + 1.2), 0.4);
    EXPECT_LT(::fabs(filtered.pose.pose.position.z - 1.2), 0.4);

    this->rig.resetFilter();

    // Test to see if the linear acceleration data is ignored when we set the
    // first covariance value to -1
    sensor_msgs::Imu imuIgnore;
    imuIgnore.linear_acceleration.x = 1000;
    imuIgnore.linear_acceleration.y = 1000;
    imuIgnore.linear_acceleration.z = 1000;
    imuIgnore.linear_acceleration_covariance[0] = -1;

    this->rig.publish(port, kPeriod50Hz, [imuIgnore](int64_t stamp) mutable {
        imuIgnore.header.stamp = stampAt(stamp);
        return imuIgnore;
    });
    this->rig.run(50 * kPeriod50Hz);

    EXPECT_LT(::fabs(filtered.pose.pose.position.x), 1e-3);
    EXPECT_LT(::fabs(filtered.pose.pose.position.y), 1e-3);
    EXPECT_LT(::fabs(filtered.pose.pose.position.z), 1e-3);

    this->rig.resetFilter();
}

TEST_F(InterfacesTest, OdomDifferentialIO)
{
    nav_msgs::Odometry odom = odomWithPosition(20.0, 10.0, -40.0);
    odom.pose.covariance[0] = 2.0;
    odom.pose.covariance[7] = 2.0;
    odom.pose.covariance[14] = 2.0;
    odom.pose.covariance[21] = 0.2;
    odom.pose.covariance[28] = 0.2;
    odom.pose.covariance[35] = 0.2;

    hypha::Arrivals<nav_msgs::Odometry>& port = this->rig.node->odom_inputs[1].port;
    const nav_msgs::Odometry& filtered = this->rig.filtered;
    this->rig.initializeAtOrigin();
    auto source = [&odom](int64_t stamp) {
        nav_msgs::Odometry sample = odom;
        sample.header.stamp = stampAt(stamp);
        return sample;
    };

    // No guaranteeing that the zero state
    // we're expecting to see here isn't just
    // a result of zeroing it out previously,
    // so check 10 times in succession.
    this->rig.publish(port, 100 * kMilli, source);
    size_t zeroCount = 0;
    while (zeroCount++ < 10) {
        this->rig.run(100 * kMilli);
        EXPECT_LT(::fabs(filtered.pose.pose.position.x), 0.01);
        EXPECT_LT(::fabs(filtered.pose.pose.position.y), 0.01);
        EXPECT_LT(::fabs(filtered.pose.pose.position.z), 0.01);
        EXPECT_LT(::fabs(filtered.pose.pose.orientation.x), 0.01);
        EXPECT_LT(::fabs(filtered.pose.pose.orientation.y), 0.01);
        EXPECT_LT(::fabs(filtered.pose.pose.orientation.z), 0.01);
        EXPECT_LT(::fabs(filtered.pose.pose.orientation.w - 1), 0.01);
    }

    for (size_t ind = 0; ind < 36; ind += 7) {
        odom.pose.covariance[ind] = 1e-6;
    }

    // Slowly move the position, and hope that the
    // differential position keeps up
    this->rig.publish(port, kPeriod20Hz, [&odom](int64_t stamp) {
        odom.pose.pose.position.x += 0.01;
        odom.pose.pose.position.y += 0.02;
        odom.pose.pose.position.z -= 0.03;
        nav_msgs::Odometry sample = odom;
        sample.header.stamp = stampAt(stamp);
        return sample;
    });
    this->rig.run(100 * kPeriod20Hz);

    EXPECT_LT(::fabs(filtered.pose.pose.position.x - 1), 0.2);
    EXPECT_LT(::fabs(filtered.pose.pose.position.y - 2), 0.4);
    EXPECT_LT(::fabs(filtered.pose.pose.position.z + 3), 0.6);

    this->rig.resetFilter();
}

TEST_F(InterfacesTest, PoseDifferentialIO)
{
    geometry_msgs::PoseWithCovarianceStamped pose;
    pose.pose.pose.position.x = 20.0;
    pose.pose.pose.position.y = 10.0;
    pose.pose.pose.position.z = -40.0;
    pose.pose.pose.orientation.w = 1;
    pose.pose.covariance[0] = 2.0;
    pose.pose.covariance[7] = 2.0;
    pose.pose.covariance[14] = 2.0;
    pose.pose.covariance[21] = 0.2;
    pose.pose.covariance[28] = 0.2;
    pose.pose.covariance[35] = 0.2;
    pose.header.frame_id = "odom";

    hypha::Arrivals<geometry_msgs::PoseWithCovarianceStamped>& port = this->rig.node->pose_inputs[1].port;
    const nav_msgs::Odometry& filtered = this->rig.filtered;
    this->rig.initializeAtOrigin();

    // No guaranteeing that the zero state
    // we're expecting to see here isn't just
    // a result of zeroing it out previously,
    // so check 10 times in succession.
    this->rig.publish(port, 100 * kMilli, [&pose](int64_t stamp) {
        geometry_msgs::PoseWithCovarianceStamped sample = pose;
        sample.header.stamp = stampAt(stamp);
        return sample;
    });
    size_t zeroCount = 0;
    while (zeroCount++ < 10) {
        this->rig.run(100 * kMilli);
        EXPECT_LT(::fabs(filtered.pose.pose.position.x), 0.01);
        EXPECT_LT(::fabs(filtered.pose.pose.position.y), 0.01);
        EXPECT_LT(::fabs(filtered.pose.pose.position.z), 0.01);
        EXPECT_LT(::fabs(filtered.pose.pose.orientation.x), 0.01);
        EXPECT_LT(::fabs(filtered.pose.pose.orientation.y), 0.01);
        EXPECT_LT(::fabs(filtered.pose.pose.orientation.z), 0.01);
        EXPECT_LT(::fabs(filtered.pose.pose.orientation.w - 1), 0.01);
    }

    // ...but only if we give the measurement a tiny covariance
    for (size_t ind = 0; ind < 36; ind += 7) {
        pose.pose.covariance[ind] = 1e-6;
    }

    // Issue this location repeatedly, and see if we get
    // a final reported position of (1, 2, -3)
    this->rig.publish(port, kPeriod20Hz, [&pose](int64_t stamp) {
        pose.pose.pose.position.x += 0.01;
        pose.pose.pose.position.y += 0.02;
        pose.pose.pose.position.z -= 0.03;
        geometry_msgs::PoseWithCovarianceStamped sample = pose;
        sample.header.stamp = stampAt(stamp);
        return sample;
    });
    this->rig.run(100 * kPeriod20Hz);

    EXPECT_LT(::fabs(filtered.pose.pose.position.x - 1), 0.2);
    EXPECT_LT(::fabs(filtered.pose.pose.position.y - 2), 0.4);
    EXPECT_LT(::fabs(filtered.pose.pose.position.z + 3), 0.6);

    this->rig.resetFilter();
}

TEST_F(InterfacesTest, ImuDifferentialIO)
{
    sensor_msgs::Imu imu;
    imu.header.frame_id = "base_link";

    tf2::Quaternion quat;
    const double roll = M_PI / 2.0;
    const double pitch = -M_PI;
    const double yaw = -M_PI / 4.0;
    quat.setRPY(roll, pitch, yaw);
    imu.orientation = tf2::toMsg(quat);

    imu.orientation_covariance[0] = 0.02;
    imu.orientation_covariance[4] = 0.02;
    imu.orientation_covariance[8] = 0.02;
    imu.angular_velocity_covariance[0] = 0.02;
    imu.angular_velocity_covariance[4] = 0.02;
    imu.angular_velocity_covariance[8] = 0.02;

    auto source = [&imu](int64_t stamp) {
        sensor_msgs::Imu sample = imu;
        sample.header.stamp = stampAt(stamp);
        return sample;
    };
    const nav_msgs::Odometry& filtered = this->rig.filtered;

    this->rig.publish(this->rig.node->imu_inputs[0].port, 100 * kMilli, source);  // Use this to move the absolute orientation
    this->rig.publish(this->rig.node->imu_inputs[1].port, 100 * kMilli, source);  // Use this to keep velocities at 0
    this->rig.run(10 * 100 * kMilli);

    this->rig.clearSources();
    this->rig.publish(this->rig.node->imu_inputs[3].port, 100 * kMilli, source);
    this->rig.run(10 * 100 * kMilli);

    double rollFinal = roll;
    double pitchFinal = pitch;
    double yawFinal = yaw;

    // Move the orientation slowly, and see if we
    // can push it to 0
    this->rig.clearSources();
    this->rig.publish(this->rig.node->imu_inputs[3].port, kPeriod20Hz, [&](int64_t stamp) {
        yawFinal -= 0.01 * (3.0 * M_PI / 4.0);
        quat.setRPY(rollFinal, pitchFinal, yawFinal);
        imu.orientation = tf2::toMsg(quat);
        return source(stamp);
    });
    this->rig.run(100 * kPeriod20Hz);

    // Move the orientation slowly, and see if we
    // can push it to 0
    this->rig.clearSources();
    this->rig.publish(this->rig.node->imu_inputs[3].port, kPeriod20Hz, [&](int64_t stamp) {
        rollFinal += 0.01 * (M_PI / 2.0);
        quat.setRPY(rollFinal, pitchFinal, yawFinal);
        imu.orientation = tf2::toMsg(quat);
        return source(stamp);
    });
    this->rig.run(100 * kPeriod20Hz);

    const Rpy rpy = rpyOf(filtered.pose.pose.orientation);
    EXPECT_LT(::fabs(rpy.roll), 0.2);
    EXPECT_LT(::fabs(rpy.pitch), 0.2);
    EXPECT_LT(::fabs(rpy.yaw), 0.2);

    this->rig.resetFilter();
}
