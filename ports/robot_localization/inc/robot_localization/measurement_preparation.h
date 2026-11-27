/*
 * Copyright (c) 2014, 2015, 2016, Charles River Analytics, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 * notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above
 * copyright notice, this list of conditions and the following
 * disclaimer in the documentation and/or other materials provided
 * with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 * contributors may be used to endorse or promote products derived
 * from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef ROBOT_LOCALIZATION_MEASUREMENT_PREPARATION_H
#define ROBOT_LOCALIZATION_MEASUREMENT_PREPARATION_H

#include "robot_localization/ros_filter_utilities.h"

#include <hypha/hypha.h>
#include <hypha/cycle_transforms.h>

#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TwistWithCovarianceStamped.h>
#include <sensor_msgs/Imu.h>

#include <tf2/LinearMath/Transform.h>
#include <tf2/transform_datatypes.h>

#include <Eigen/Dense>

#include <map>
#include <string>
#include <vector>

namespace RobotLocalization
{

//! @brief What the preparation remembers of each topic between its messages
//!
struct SensorMemory
{
  //! @brief Stores the first measurement from each topic for relative measurements
  //!
  //! When a given sensor is being integrated in relative mode, its first measurement
  //! is effectively treated as an offset, and future measurements have this first
  //! measurement removed before they are fused. This variable stores the initial
  //! measurements. Note that this is different from using differential mode, as in
  //! differential mode, pose data is converted to twist data, resulting in boundless
  //! error growth for the variables being fused. With relative measurements, the
  //! vehicle will start with a 0 heading and position, but the measurements are still
  //! fused absolutely.
  std::map<std::string, tf2::Transform> initialMeasurements;

  //! @brief We also need the previous covariance matrix for differential data
  //!
  std::map<std::string, Eigen::MatrixXd> previousMeasurementCovariances;

  //! @brief Stores the last measurement from a given topic for differential integration
  //!
  //! To carry out differential integration, we have to (1) transform
  //! that into the target frame (probably the frame specified by
  //! the odom frame), (2) "subtract"  the previous measurement from
  //! the current measurement, and then (3) transform it again by the previous
  //! state estimate. This holds the measurements used for step (2).
  //!
  std::map<std::string, tf2::Transform> previousMeasurements;

  //! @brief Store the last time a message from each topic was received
  //!
  //! If we're getting messages rapidly, we may accidentally get
  //! an older message arriving after a newer one. This variable keeps
  //! track of the most recent message time for each subscribed message
  //! topic. We also use it when listening to odometry messages to
  //! determine if we should be using messages from that topic.
  //!
  std::map<std::string, hypha::Time> lastMessageTimes;
};

//! @brief What the preparation functions read of the filter and of the node in one step
//!
struct PreparationContext
{
  //! @brief The transform lookups of the step (they never wait)
  const hypha::Transforms &transforms;

  //! @brief The state of the filter
  const Eigen::VectorXd &state;

  //! @brief Calculated angular acceleration from time-differencing
  const tf2::Vector3 &angularAcceleration;

  //! @brief tf frame name for the robot's body frame
  const std::string &baseLinkFrameId;

  //! @brief tf frame name that is the parent frame of the transform that this node will calculate and broadcast
  const std::string &worldFrameId;

  //! @brief Whether or not we're in 2D mode
  const bool twoDMode;

  //! @brief What is the acceleration in Z due to gravity (m/s^2)?
  const double gravitationalAcc;

  //! @brief When true, do not print warnings for tf lookup failures
  const bool tfSilentFailure;

  SensorMemory &memory;
};

//! @brief Method for zeroing out 3D variables within measurements
//! @param[out] measurement - The measurement whose 3D variables will be zeroed out
//! @param[out] measurementCovariance - The covariance of the measurement
//! @param[out] updateVector - The boolean update vector of the measurement
//!
//! If we're in 2D mode, then for every measurement from every sensor, we call this.
//! It sets the 3D variables to 0, gives those variables tiny variances, and sets
//! their updateVector values to 1.
//!
void forceTwoD(Eigen::VectorXd &measurement,
               Eigen::MatrixXd &measurementCovariance,
               std::vector<int> &updateVector);

//! @brief Utility method for copying covariances from ROS covariance arrays
//! to Eigen matrices
//!
//! @param[in] arr - The source array for the covariance data
//! @param[in] covariance - The destination matrix for the covariance data
//! @param[in] dimension - The number of values to copy, starting at the offset
//!
void copyCovariance(const double *arr,
                    Eigen::MatrixXd &covariance,
                    const size_t dimension);

//! @brief Utility method for copying covariances from Eigen matrices to ROS
//! covariance arrays
//!
//! @param[in] covariance - The source matrix for the covariance data
//! @param[in] arr - The destination array
//! @param[in] dimension - The number of values to copy
//!
void copyCovariance(const Eigen::MatrixXd &covariance,
                    double *arr,
                    const size_t dimension);

//! @brief Prepares an IMU message's linear acceleration for integration into the filter
//! @param[in] context - What the preparation reads of the filter and the node
//! @param[in] msg - The IMU message to prepare
//! @param[in] stamp - The time stamp of the message
//! @param[in] targetFrame - The target tf frame
//! @param[in] relative - Whether this measurement is processed relative to the first
//! @param[in] removeGravitationalAcc - Whether we remove the acceleration due to gravity
//! @param[in,out] updateVector - The update vector for the data source
//! @param[out] measurement - The twist data converted to a measurement
//! @param[out] measurementCovariance - The covariance of the converted measurement
//! @return true indicates that the measurement was successfully prepared, false otherwise
//!
bool prepareAcceleration(const PreparationContext &context,
                         const sensor_msgs::Imu &msg,
                         const hypha::Time &stamp,
                         const std::string &targetFrame,
                         const bool relative,
                         const bool removeGravitationalAcc,
                         std::vector<int> &updateVector,
                         Eigen::VectorXd &measurement,
                         Eigen::MatrixXd &measurementCovariance);

//! @brief Prepares a pose message for integration into the filter
//! @param[in] context - What the preparation reads of the filter and the node
//! @param[in] msg - The pose message to prepare
//! @param[in] stamp - The time stamp of the message
//! @param[in] topicName - The name of the topic over which this message was received
//! @param[in] targetFrame - The target tf frame
//! @param[in] sourceFrame - The source tf frame
//! @param[in] differential - Whether we're carrying out differential integration
//! @param[in] relative - Whether this measurement is processed relative to the first
//! @param[in] imuData - Whether this measurement is from an IMU
//! @param[in,out] updateVector - The update vector for the data source
//! @param[out] measurement - The pose data converted to a measurement
//! @param[out] measurementCovariance - The covariance of the converted measurement
//! @return true indicates that the measurement was successfully prepared, false otherwise
//!
bool preparePose(const PreparationContext &context,
                 const geometry_msgs::PoseWithCovarianceStamped &msg,
                 const hypha::Time &stamp,
                 const std::string &topicName,
                 const std::string &targetFrame,
                 const std::string &sourceFrame,
                 const bool differential,
                 const bool relative,
                 const bool imuData,
                 std::vector<int> &updateVector,
                 Eigen::VectorXd &measurement,
                 Eigen::MatrixXd &measurementCovariance);

//! @brief Prepares a twist message for integration into the filter
//! @param[in] context - What the preparation reads of the filter and the node
//! @param[in] msg - The twist message to prepare
//! @param[in] stamp - The time stamp of the message
//! @param[in] targetFrame - The target tf frame
//! @param[in,out] updateVector - The update vector for the data source
//! @param[out] measurement - The twist data converted to a measurement
//! @param[out] measurementCovariance - The covariance of the converted measurement
//! @return true indicates that the measurement was successfully prepared, false otherwise
//!
bool prepareTwist(const PreparationContext &context,
                  const geometry_msgs::TwistWithCovarianceStamped &msg,
                  const hypha::Time &stamp,
                  const std::string &targetFrame,
                  std::vector<int> &updateVector,
                  Eigen::VectorXd &measurement,
                  Eigen::MatrixXd &measurementCovariance);

}  // namespace RobotLocalization

#endif  // ROBOT_LOCALIZATION_MEASUREMENT_PREPARATION_H
