/*
 *  Copyright (C) 2010, CCNY Robotics Lab
 *  Ivan Dryanovski <ivan.dryanovski@gmail.com>
 *
 *  http://robotics.ccny.cuny.edu
 *
 *  Based on implementation of Madgwick's IMU and AHRS algorithms.
 *  http://www.x-io.co.uk/node/8#open_source_ahrs_and_imu_algorithms
 *
 *
 *  This program is free software: you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation, either version 3 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "imu_filter_madgwick/imu_filter_ros.h"

#include <hypha/companions/node_state.h>
#include "imu_filter_madgwick/stateless_orientation.h"
#include "geometry_msgs/TransformStamped.h"
#include "geometry_msgs/PoseStamped.h"
#include <hypha/message_stamp.h>
#include <hypha_log/hypha_log.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <memory>

HYPHA_LOG_MODULE_INIT("imu_filter_node")

ImuFilterRos::ImuFilterRos()
    : initialized_(false)
{
    HYPHA_LOG_INFO("Starting ImuFilter");

    // **** get paramters
    this->stateless_ = hypha::config().required<bool>("stateless");
    this->reverse_tf_ = hypha::config().required<bool>("reverse_tf");
    this->fixed_frame_ = hypha::config().required<std::string>("fixed_frame", hypha::constraints::nonempty());
    this->remove_gravity_vector_ = hypha::config().required<bool>("remove_gravity_vector");
    double time_jump_threshold = hypha::config().required<double>("time_jump_threshold");
    this->time_jump_threshold_ = hypha::Duration::fromSeconds(time_jump_threshold);

    double yaw_offset = hypha::config().required<double>("yaw_offset");
    double declination = hypha::config().required<double>("declination");
    // create yaw offset quaternion
    yaw_offset_total_ = yaw_offset - declination;
    yaw_offsets_.setRPY(
        0, 0,
        yaw_offset_total_);  // Create this quaternion for yaw offset (radians)

    std::string world_frame = hypha::config().required<std::string>("world_frame", hypha::constraints::nonempty());

    if (world_frame == "ned")
    {
        world_frame_ = WorldFrame::NED;
    } else if (world_frame == "nwu")
    {
        world_frame_ = WorldFrame::NWU;
    } else if (world_frame == "enu")
    {
        world_frame_ = WorldFrame::ENU;
    } else
    {
        HYPHA_LOG_ERROR("The parameter world_frame was set to invalid value '{}'.", world_frame);
        HYPHA_LOG_ERROR("Valid values are 'enu', 'ned' and 'nwu'. Setting to 'enu'.");
        world_frame_ = WorldFrame::ENU;
    }
    filter_.setWorldFrame(world_frame_);

    constant_dt_ = hypha::config().required<double>("constant_dt");
    // check for illegal constant_dt values
    if (constant_dt_ < 0.0)
    {
        HYPHA_LOG_FATAL("constant_dt parameter is {:f}, must be >= 0.0. Setting to 0.0",
                        constant_dt_);
        constant_dt_ = 0.0;
    }

    // if constant_dt_ is 0.0 (default), use IMU timestamp to determine dt
    // otherwise, it will be constant
    if (constant_dt_ == 0.0)
        HYPHA_LOG_INFO("Using dt computed from message headers");
    else
        HYPHA_LOG_INFO("Using constant dt of {:f} sec", constant_dt_);

    if (remove_gravity_vector_)
        HYPHA_LOG_INFO("The gravity vector will be removed from the acceleration");
    else
        HYPHA_LOG_INFO("The gravity vector is kept in the IMU message.");

    last_ros_time_ = hypha::now();

    // **** the filter gains and the magnetometer bias: the values of the reconfigure
    // server, read once from the TOML file
    double gain = hypha::config().required<double>("gain", hypha::constraints::range(0.0, 1.0));
    double zeta = hypha::config().required<double>("zeta", hypha::constraints::range(-1.0, 1.0));
    filter_.setAlgorithmGain(gain);
    filter_.setDriftBiasGain(zeta);
    HYPHA_LOG_INFO("Imu filter gain set to {:f}", gain);
    HYPHA_LOG_INFO("Gyro drift bias set to {:f}", zeta);
    mag_bias_.x = hypha::config().required<double>("mag_bias_x", hypha::constraints::range(-10.0, 10.0));
    mag_bias_.y = hypha::config().required<double>("mag_bias_y", hypha::constraints::range(-10.0, 10.0));
    mag_bias_.z = hypha::config().required<double>("mag_bias_z", hypha::constraints::range(-10.0, 10.0));
    double orientation_stddev = hypha::config().required<double>(
        "orientation_stddev", hypha::constraints::range(0.0, 100.0));
    orientation_variance_ = orientation_stddev * orientation_stddev;
    HYPHA_LOG_INFO("Magnetometer bias values: {:f} {:f} {:f}", mag_bias_.x, mag_bias_.y,
                   mag_bias_.z);
}

ImuFilterRos::~ImuFilterRos()
{
    // The framework stops the cycle with the node, after this body: no callback runs after we're destroyed
    HYPHA_LOG_INFO("Destroying ImuFilter");
}

void ImuFilterRos::setup(hypha::Node&)
{
    this->setTrigger(this->imu_raw);
}

hypha::State ImuFilterRos::step(const hypha::CycleTime&)
{
    if (!this->mag.enabled())
    {
        for (const ImuMsg& imu_msg_raw : this->imu_raw.samples())
        {
            const std::optional<hypha::Time> time = hypha::fromRosTime(imu_msg_raw.header.stamp);
            if (!time.has_value())
            {
                HYPHA_LOG_WARN_THROTTLE(5.0, "The IMU message time stamp is not a time; the message is dropped");
                continue;
            }
            this->imuCallback(imu_msg_raw, *time);
        }
        return hypha::companions::stateOf(this->imu_raw, "IMU");
    }

    // Each IMU message is paired with the magnetometer message of this step that is nearest in
    // time. A magnetometer message that came before the step is not kept, so an IMU message
    // with none in its own step is dropped.
    for (const ImuMsg& imu_msg_raw : this->imu_raw.samples())
    {
        const std::optional<hypha::Time> time = hypha::fromRosTime(imu_msg_raw.header.stamp);
        if (!time.has_value())
        {
            HYPHA_LOG_WARN_THROTTLE(5.0, "The IMU message time stamp is not a time; the message is dropped");
            continue;
        }
        const MagMsg* pair = nullptr;
        std::int64_t pairGap = 0;
        for (const MagMsg& mag_msg : this->mag.samples())
        {
            const std::optional<hypha::Time> magTime = hypha::fromRosTime(mag_msg.header.stamp);
            if (!magTime.has_value())
            {
                continue;
            }
            const std::int64_t gap = std::abs((*magTime - *time).nanos());
            if (pair == nullptr || gap < pairGap)
            {
                pair = &mag_msg;
                pairGap = gap;
            }
        }
        if (pair == nullptr)
        {
            HYPHA_LOG_WARN_THROTTLE(5.0, "No magnetometer message came in this step for an IMU message; it is dropped");
            continue;
        }
        this->imuMagCallback(imu_msg_raw, *pair, *time);
    }
    return hypha::companions::stateOf(this->imu_raw, "IMU", this->mag, "magnetometer");
}

void ImuFilterRos::imuCallback(const ImuMsg& imu_msg_raw, hypha::Time time)
{
    checkTimeJump();

    const geometry_msgs::Vector3& ang_vel = imu_msg_raw.angular_velocity;
    const geometry_msgs::Vector3& lin_acc = imu_msg_raw.linear_acceleration;

    imu_frame_ = imu_msg_raw.header.frame_id;

    if (!initialized_ || stateless_)
    {
        geometry_msgs::Quaternion init_q;
        if (!StatelessOrientation::computeOrientation(world_frame_, lin_acc,
                                                      init_q))
        {
            HYPHA_LOG_WARN_THROTTLE(5.0,
                              "The IMU seems to be in free fall, cannot "
                              "determine gravity direction!");
            return;
        }
        filter_.setOrientation(init_q.w, init_q.x, init_q.y, init_q.z);
    }

    if (!initialized_)
    {
        HYPHA_LOG_INFO("First IMU message received.");

        // initialize time
        last_time_ = time;
        initialized_ = true;
    }

    // determine dt: either constant, or from IMU timestamp
    float dt;
    if (constant_dt_ > 0.0)
        dt = constant_dt_;
    else
    {
        dt = (time - last_time_).seconds();
        if (time.isZero())
            HYPHA_LOG_WARN_THROTTLE(
                5.0,
                "The IMU message time stamp is zero, and the parameter "
                "constant_dt is not set! The filter will not update the orientation.");
    }

    last_time_ = time;

    if (!stateless_)
        filter_.madgwickAHRSupdateIMU(ang_vel.x, ang_vel.y, ang_vel.z,
                                      lin_acc.x, lin_acc.y, lin_acc.z, dt);

    publishFilteredMsg(imu_msg_raw, time);
    if (tf.enabled()) publishTransform(imu_msg_raw);
}

void ImuFilterRos::imuMagCallback(const ImuMsg& imu_msg_raw,
                                  const MagMsg& mag_msg, hypha::Time time)
{
    checkTimeJump();

    const geometry_msgs::Vector3& ang_vel = imu_msg_raw.angular_velocity;
    const geometry_msgs::Vector3& lin_acc = imu_msg_raw.linear_acceleration;
    const geometry_msgs::Vector3& mag_fld = mag_msg.magnetic_field;

    imu_frame_ = imu_msg_raw.header.frame_id;

    /*** Compensate for hard iron ***/
    geometry_msgs::Vector3 mag_compensated;
    mag_compensated.x = mag_fld.x - mag_bias_.x;
    mag_compensated.y = mag_fld.y - mag_bias_.y;
    mag_compensated.z = mag_fld.z - mag_bias_.z;

    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;

    if (!initialized_ || stateless_)
    {
        // wait for mag message without NaN / inf
        if (!std::isfinite(mag_fld.x) || !std::isfinite(mag_fld.y) ||
            !std::isfinite(mag_fld.z))
        {
            return;
        }

        geometry_msgs::Quaternion init_q;
        if (!StatelessOrientation::computeOrientation(world_frame_, lin_acc,
                                                      mag_compensated, init_q))
        {
            HYPHA_LOG_WARN_THROTTLE(
                5.0,
                "The IMU seems to be in free fall or close to magnetic north "
                "pole, cannot determine gravity direction!");
            return;
        }
        filter_.setOrientation(init_q.w, init_q.x, init_q.y, init_q.z);
    }

    if (!initialized_)
    {
        HYPHA_LOG_INFO("First pair of IMU and magnetometer messages received.");

        // initialize time
        last_time_ = time;
        initialized_ = true;
    }

    // determine dt: either constant, or from IMU timestamp
    float dt;
    if (constant_dt_ > 0.0)
        dt = constant_dt_;
    else
    {
        dt = (time - last_time_).seconds();
        if (time.isZero())
            HYPHA_LOG_WARN_THROTTLE(
                5.0,
                "The IMU message time stamp is zero, and the parameter "
                "constant_dt is not set! The filter will not update the orientation.");
    }

    last_time_ = time;

    if (!stateless_)
        filter_.madgwickAHRSupdate(ang_vel.x, ang_vel.y, ang_vel.z, lin_acc.x,
                                   lin_acc.y, lin_acc.z, mag_compensated.x,
                                   mag_compensated.y, mag_compensated.z, dt);

    publishFilteredMsg(imu_msg_raw, time);
    if (tf.enabled()) publishTransform(imu_msg_raw);

    if (rpy_raw.enabled())
    {
        geometry_msgs::Quaternion orientation;
        if (StatelessOrientation::computeOrientation(
                world_frame_, lin_acc, mag_compensated, orientation))
        {
            tf2::Matrix3x3(tf2::Quaternion(orientation.x, orientation.y,
                                           orientation.z, orientation.w))
                .getRPY(roll, pitch, yaw, 0);
            publishRawMsg(time, roll, pitch, yaw);
        }
    }
}

void ImuFilterRos::publishTransform(const ImuMsg& imu_msg_raw)
{
    double q0, q1, q2, q3;
    filter_.getOrientation(q0, q1, q2, q3);
    geometry_msgs::TransformStamped transform;
    transform.header.stamp = imu_msg_raw.header.stamp;
    if (reverse_tf_)
    {
        transform.header.frame_id = imu_frame_;
        transform.child_frame_id = fixed_frame_;
        transform.transform.rotation.w = q0;
        transform.transform.rotation.x = -q1;
        transform.transform.rotation.y = -q2;
        transform.transform.rotation.z = -q3;
    } else
    {
        transform.header.frame_id = fixed_frame_;
        transform.child_frame_id = imu_frame_;
        transform.transform.rotation.w = q0;
        transform.transform.rotation.x = q1;
        transform.transform.rotation.y = q2;
        transform.transform.rotation.z = q3;
    }
    tf2_msgs::TFMessage message;
    message.transforms.push_back(transform);
    this->tf.send(message);
}

/**
 * @brief Applies yaw offset quaternion (yaw offset - declination) to the
 *orientation quaternion. Alters the quaternion if there is a yaw offset.
 * @param q0 quaternion x component
 * @param q1 quaternion y component
 * @param q2 quaternion z component
 * @param q3 quaternion w component
 **/
void ImuFilterRos::applyYawOffset(double& q0, double& q1, double& q2,
                                  double& q3)
{
    if (yaw_offset_total_ != 0.0)
    {
        tf2::Quaternion offset_orientation =
            yaw_offsets_ * tf2::Quaternion(q1, q2, q3, q0);
        offset_orientation.normalize();
        q1 = offset_orientation.x();
        q2 = offset_orientation.y();
        q3 = offset_orientation.z();
        q0 = offset_orientation.w();
    }
}

void ImuFilterRos::publishFilteredMsg(const ImuMsg& imu_msg_raw, hypha::Time time)
{
    double q0, q1, q2, q3;
    filter_.getOrientation(q0, q1, q2, q3);
    // apply yaw offsets
    applyYawOffset(q0, q1, q2, q3);

    // create and publish filtered IMU message
    std::shared_ptr<ImuMsg> imu_msg =
        std::make_shared<ImuMsg>(imu_msg_raw);

    imu_msg->orientation.w = q0;
    imu_msg->orientation.x = q1;
    imu_msg->orientation.y = q2;
    imu_msg->orientation.z = q3;

    imu_msg->orientation_covariance[0] = orientation_variance_;
    imu_msg->orientation_covariance[1] = 0.0;
    imu_msg->orientation_covariance[2] = 0.0;
    imu_msg->orientation_covariance[3] = 0.0;
    imu_msg->orientation_covariance[4] = orientation_variance_;
    imu_msg->orientation_covariance[5] = 0.0;
    imu_msg->orientation_covariance[6] = 0.0;
    imu_msg->orientation_covariance[7] = 0.0;
    imu_msg->orientation_covariance[8] = orientation_variance_;

    if (remove_gravity_vector_)
    {
        float gx, gy, gz;
        filter_.getGravity(gx, gy, gz);
        imu_msg->linear_acceleration.x -= gx;
        imu_msg->linear_acceleration.y -= gy;
        imu_msg->linear_acceleration.z -= gz;
    }

    this->imu_filtered.send(*imu_msg);

    if (rpy_filtered.enabled())
    {
        geometry_msgs::Vector3Stamped rpy;
        tf2::Matrix3x3(tf2::Quaternion(q1, q2, q3, q0))
            .getRPY(rpy.vector.x, rpy.vector.y, rpy.vector.z);

        rpy.header = imu_msg_raw.header;
        rpy_filtered.send(rpy);
    }

    if (orientation_filtered.enabled())
    {
        publishOrientationFiltered(imu_msg, time);
    }
}

void ImuFilterRos::publishOrientationFiltered(const ImuMsg::ConstPtr& imu_msg, hypha::Time time)
{
    // The held message is tried first, once. Whatever this callback cannot send is held
    // for the next one, so at most one message is held and a newer one replaces it.
    if (this->held_orientation_.has_value())
    {
        const HeldOrientation held = *this->held_orientation_;
        this->held_orientation_.reset();
        if (!this->sendOrientationFiltered(held.imu, held.time))
        {
            HYPHA_LOG_WARN_THROTTLE(1.0, "orientation_filtered: a message is dropped, its transform was not found at the next callback");
        }
    }
    if (!this->sendOrientationFiltered(imu_msg, time))
    {
        this->held_orientation_ = HeldOrientation{imu_msg, time};
    }
}

bool ImuFilterRos::sendOrientationFiltered(const ImuMsg::ConstPtr& imu_msg, hypha::Time time)
{
    geometry_msgs::PoseStamped pose_msg;
    pose_msg.header.stamp = imu_msg->header.stamp;
    pose_msg.header.frame_id = fixed_frame_;
    pose_msg.pose.orientation = imu_msg->orientation;

    // get the current transform from the fixed frame to the imu frame. A lookup never
    // waits: a transform that is not there yet is held by the caller, or dropped.
    const auto transform = this->transforms.lookup(fixed_frame_, imu_msg->header.frame_id, time);
    if (!transform.has_value())
    {
        HYPHA_LOG_TRACE("orientation_filtered: transform not found yet ({}); the message is held", hypha::name(transform.error()));
        return false;
    }

    pose_msg.pose.position.x = transform->transform.translation.x;
    pose_msg.pose.position.y = transform->transform.translation.y;
    pose_msg.pose.position.z = transform->transform.translation.z;

    this->orientation_filtered.send(pose_msg);
    return true;
}

void ImuFilterRos::publishRawMsg(hypha::Time t, float roll, float pitch,
                                 float yaw)
{
    geometry_msgs::Vector3Stamped rpy;
    rpy.vector.x = roll;
    rpy.vector.y = pitch;
    rpy.vector.z = yaw;
    rpy.header.stamp = hypha::toRosTime(t);
    rpy.header.frame_id = imu_frame_;
    rpy_raw.send(rpy);
}

void ImuFilterRos::reset()
{
    filter_.reset();
    initialized_ = false;
    last_time_ = {};
    last_ros_time_ = hypha::now();
}

void ImuFilterRos::checkTimeJump()
{
    const auto now = hypha::now();
    if (last_ros_time_.isZero() || last_ros_time_ <= now + time_jump_threshold_)
    {
        last_ros_time_ = now;
        return;
    }

    HYPHA_LOG_WARN("Detected jump back in time of {:.1f} s. Resetting IMU filter.",
                   (last_ros_time_ - now).seconds());

    if (time_jump_threshold_.isZero() && !hypha::isSimTime())
        HYPHA_LOG_INFO(
            "To ignore short time jumps back, use the time_jump_threshold key "
            "of the parameter file.");

    reset();
}
