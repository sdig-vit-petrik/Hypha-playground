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

#ifndef IMU_FILTER_MADWICK_IMU_FILTER_ROS_H
#define IMU_FILTER_MADWICK_IMU_FILTER_ROS_H

#include <hypha/hypha.h>
#include <hypha/tf/transforms.h>

#include <sensor_msgs/Imu.h>
#include <sensor_msgs/MagneticField.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <tf2_msgs/TFMessage.h>
#include <tf2/LinearMath/Quaternion.h>

#include <cstdint>
#include <optional>
#include <string>

#include "imu_filter_madgwick/imu_filter.h"

class ImuFilterRos final : public hypha::CycleNode
{
    typedef sensor_msgs::Imu ImuMsg;
    typedef sensor_msgs::MagneticField MagMsg;

  public:
    // **** ports: every topic comes from the TOML file. An empty topic switches an optional
    // port off.

    // IMU messages trigger the step; the magnetometer messages are read for the pairs.
    hypha::Arrivals<ImuMsg> imu_raw{*this, "imu_raw"};
    hypha::Arrivals<MagMsg> mag{*this, "mag", optionalTopic};

    hypha::Output<ImuMsg>                        imu_filtered{*this, "imu_filtered"};
    hypha::Output<tf2_msgs::TFMessage>           tf{*this, "tf", optionalTopic};
    hypha::Output<geometry_msgs::Vector3Stamped> rpy_filtered{*this, "rpy_filtered", optionalTopic};
    hypha::Output<geometry_msgs::Vector3Stamped> rpy_raw{*this, "rpy_raw", optionalTopic};
    // The held message and the new one may both go out in one step.
    hypha::Output<geometry_msgs::PoseStamped> orientation_filtered{
        *this, "orientation_filtered", optionalTopic, perStep(2)};

    hypha::Transforms transforms{*this};

    ImuFilterRos();
    virtual ~ImuFilterRos();

    //! \brief Reset the filter to the initial state.
    void reset();

    // Each IMU message runs one step: the IMU input is the trigger.
    void setup(hypha::Node& node) override;
    hypha::State step(const hypha::CycleTime& time) override;

  private:
    // **** paramaters
    WorldFrame::WorldFrame world_frame_;
    bool stateless_;
    bool reverse_tf_;
    std::string fixed_frame_;
    std::string imu_frame_;
    double constant_dt_;
    geometry_msgs::Vector3 mag_bias_;
    double orientation_variance_;
    hypha::Duration time_jump_threshold_;
    bool remove_gravity_vector_;
    double yaw_offset_total_;
    tf2::Quaternion yaw_offsets_;

    // **** state variables
    bool initialized_;
    hypha::Time last_time_;
    hypha::Time last_ros_time_;


    // A filtered message whose transform was not found yet. It is held for one callback.
    struct HeldOrientation
    {
        ImuMsg::ConstPtr imu;
        hypha::Time time;
    };
    std::optional<HeldOrientation> held_orientation_;

    // **** filter implementation
    ImuFilter filter_;

    // **** member functions
    void imuMagCallback(const ImuMsg& imu_msg_raw, const MagMsg& mag_msg, hypha::Time time);

    void imuCallback(const ImuMsg& imu_msg_raw, hypha::Time time);

    void publishFilteredMsg(const ImuMsg& imu_msg_raw, hypha::Time time);
    void publishOrientationFiltered(const ImuMsg::ConstPtr& imu_msg, hypha::Time time);
    bool sendOrientationFiltered(const ImuMsg::ConstPtr& imu_msg, hypha::Time time);
    void publishTransform(const ImuMsg& imu_msg_raw);

    void publishRawMsg(hypha::Time t, float roll, float pitch, float yaw);

    void applyYawOffset(double& q0, double& q1, double& q2, double& q3);
    //! \brief Check whether ROS time has jumped back. If so, reset the filter.
    void checkTimeJump();
};

#endif  // IMU_FILTER_IMU_MADWICK_FILTER_ROS_H
