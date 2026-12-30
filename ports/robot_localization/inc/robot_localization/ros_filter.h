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

#ifndef ROBOT_LOCALIZATION_ROS_FILTER_H
#define ROBOT_LOCALIZATION_ROS_FILTER_H

#include "robot_localization/ekf.h"
#include "robot_localization/filter_base.h"
#include "robot_localization/filter_common.h"
#include "robot_localization/measurement_preparation.h"
#include "robot_localization/ros_filter_utilities.h"

#include <hypha/diagnostic_functions.h>
#include <hypha/diagnostic_updater.h>
#include <hypha/hypha.h>
#include <hypha/tf/transforms.h>

#include <diagnostic_msgs/DiagnosticArray.h>

#include <geometry_msgs/AccelWithCovarianceStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <geometry_msgs/TwistWithCovarianceStamped.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <tf2_msgs/TFMessage.h>

#include <tf2/LinearMath/Vector3.h>

#include <Eigen/Dense>

#include <deque>
#include <optional>
#include <queue>
#include <string>
#include <vector>

namespace RobotLocalization
{

struct CallbackData
{
  CallbackData() = default;

  CallbackData(const std::string &topicName,
               const std::vector<int> &updateVector,
               const int updateSum,
               const bool differential,
               const bool relative,
               const bool pose_use_child_frame,
               const double rejectionThreshold,
               const bool removeGravitationalAcc = false) :
    topicName_(topicName),
    updateVector_(updateVector),
    updateSum_(updateSum),
    differential_(differential),
    relative_(relative),
    pose_use_child_frame_(pose_use_child_frame),
    rejectionThreshold_(rejectionThreshold),
    removeGravitationalAcc_(removeGravitationalAcc)
  {
  }

  std::string topicName_;
  std::vector<int> updateVector_;
  int updateSum_ = 0;
  bool differential_ = false;
  bool relative_ = false;
  bool pose_use_child_frame_ = false;
  double rejectionThreshold_ = 0.0;

  //! If including acceleration for each IMU input, whether or not we remove acceleration due to gravity
  bool removeGravitationalAcc_ = false;
};

typedef std::priority_queue<MeasurementPtr, std::vector<MeasurementPtr>, Measurement> MeasurementQueue;

//! @brief The EKF of robot_localization as a cycle node
//!
//! One step per period of `frequency`: it takes the samples that arrived on every input,
//! queues them in the order of their header stamps, integrates the queue into the filter
//! and publishes the filtered state, as the timer callback of the ROS node did.
//!
class RosEkf : public hypha::CycleNode
{
  public:
    // Each input is a table [ports.inputs.<name>] with its topic, its silence_ms, its per_step
    // (the samples it hands over in one step) and its fusion settings. The names are listed in
    // the keys odom_inputs, imu_inputs, pose_inputs and twist_inputs of the parameter file:
    // a table cannot be enumerated (Hypha issue #234).

    //! @brief An odometry input: its pose and its twist go to the filter separately
    struct OdomInput
    {
      OdomInput(hypha::Cycle &cycle, const std::string &name);

      std::string name;
      hypha::Arrivals<nav_msgs::Odometry> port;
      CallbackData pose;
      CallbackData twist;
    };

    //! @brief An IMU input: its orientation, angular velocity and linear acceleration go to the filter separately
    struct ImuInput
    {
      ImuInput(hypha::Cycle &cycle, const std::string &name);

      std::string name;
      hypha::Arrivals<sensor_msgs::Imu> port;
      CallbackData pose;
      CallbackData twist;
      CallbackData accel;
    };

    struct PoseInput
    {
      PoseInput(hypha::Cycle &cycle, const std::string &name);

      std::string name;
      hypha::Arrivals<geometry_msgs::PoseWithCovarianceStamped> port;
      CallbackData data;
    };

    struct TwistInput
    {
      TwistInput(hypha::Cycle &cycle, const std::string &name);

      std::string name;
      hypha::Arrivals<geometry_msgs::TwistWithCovarianceStamped> port;
      CallbackData data;
    };

    std::deque<OdomInput> odom_inputs;
    std::deque<ImuInput> imu_inputs;
    std::deque<PoseInput> pose_inputs;
    std::deque<TwistInput> twist_inputs;

    //! @brief Subscribes to the set_pose topic (usually published from rviz). Message
    //! type is geometry_msgs/PoseWithCovarianceStamped.
    //!
    hypha::Arrivals<geometry_msgs::PoseWithCovarianceStamped> set_pose{*this, "set_pose", optionalTopic, advisory};

    //! @brief The transforms of the sensor frames, and base_link to odom for the map frame
    hypha::Transforms transforms{*this};

    hypha::Output<nav_msgs::Odometry> odometry_filtered{*this, "odometry_filtered"};

    //! @brief The transform from the world_frame to the base_link_frame (publish_tf in ROS 1)
    hypha::Output<tf2_msgs::TFMessage> tf{*this, "tf", optionalTopic};

    //! @brief The optional acceleration output (publish_acceleration in ROS 1)
    hypha::Output<geometry_msgs::AccelWithCovarianceStamped> accel_filtered{*this, "accel_filtered", optionalTopic};

    //! @brief The diagnostics: the rate of odometry/filtered (print_diagnostics in ROS 1)
    hypha::Output<diagnostic_msgs::DiagnosticArray> diagnostics{*this, "diagnostics", optionalTopic};

    //! @brief Constructor
    //!
    //! Reads the parameters of the node and creates the input ports.
    //!
    RosEkf();

    //! @brief Resets the filter to its initial state
    //!
    void reset();

    //! @brief Sets the rate of the cycle
    void setup(hypha::Node &node) override;

    //! @brief Takes the samples of every input, then runs one periodic update
    hypha::State step(const hypha::CycleTime &time) override;

    //! @brief Callback method for receiving all acceleration (IMU) messages
    //! @param[in] msg - The ROS IMU message to take in.
    //! @param[in] stamp - The time stamp of the message
    //! @param[in] callbackData - Relevant static callback data
    //! @param[in] targetFrame - The target frame_id into which to transform the data
    //!
    void accelerationCallback(const sensor_msgs::Imu &msg,
                              const hypha::Time &stamp,
                              const CallbackData &callbackData,
                              const std::string &targetFrame);

    //! @brief Adds a measurement to the queue of measurements to be processed
    //!
    //! @param[in] topicName - The name of the measurement source (only used for debugging)
    //! @param[in] measurement - The measurement to enqueue
    //! @param[in] measurementCovariance - The covariance of the measurement
    //! @param[in] updateVector - The boolean vector that specifies which variables to update from this measurement
    //! @param[in] mahalanobisThresh - Threshold, expressed as a Mahalanobis distance, for outlier rejection
    //! @param[in] time - The time of arrival
    //!
    void enqueueMeasurement(const std::string &topicName,
                            const Eigen::VectorXd &measurement,
                            const Eigen::MatrixXd &measurementCovariance,
                            const std::vector<int> &updateVector,
                            const double mahalanobisThresh,
                            const hypha::Time &time);

    //! @brief Retrieves the EKF's output for broadcasting
    //! @param[out] message - The standard ROS odometry message to be filled
    //! @return true if the filter is initialized, false otherwise
    //!
    bool getFilteredOdometryMessage(nav_msgs::Odometry &message);

    //! @brief Retrieves the EKF's acceleration output for broadcasting
    //! @param[out] message - The standard ROS acceleration message to be filled
    //! @return true if the filter is initialized, false otherwise
    //!
    bool getFilteredAccelMessage(geometry_msgs::AccelWithCovarianceStamped &message);

    //! @brief Callback method for receiving all IMU messages
    //! @param[in] msg - The ROS IMU message to take in.
    //! @param[in] stamp - The time stamp of the message
    //! @param[in] topicName - The topic name for the IMU message (only used for debug output)
    //! @param[in] poseCallbackData - Relevant static callback data for orientation variables
    //! @param[in] twistCallbackData - Relevant static callback data for angular velocity variables
    //! @param[in] accelCallbackData - Relevant static callback data for linear acceleration variables
    //!
    //! This method separates out the orientation, angular velocity, and linear acceleration data and
    //! passed each on to its respective callback.
    //!
    void imuCallback(const sensor_msgs::Imu &msg, const hypha::Time &stamp, const std::string &topicName,
      const CallbackData &poseCallbackData, const CallbackData &twistCallbackData,
      const CallbackData &accelCallbackData);

    //! @brief Processes all measurements in the measurement queue, in temporal order
    //!
    //! @param[in] currentTime - The time at which to carry out integration (the current time)
    //!
    void integrateMeasurements(const hypha::Time &currentTime);

    //! @brief Differentiate angular velocity for angular acceleration
    //!
    //! @param[in] currentTime - The time at which to carry out differentiation (the current time)
    //!
    //! Maybe more state variables can be time-differentiated to estimate higher-order states,
    //! but now we only focus on obtaining the angular acceleration. It implements a backward-
    //! Euler differentiation.
    //!
    void differentiateMeasurements(const hypha::Time &currentTime);

    //! @brief Callback method for receiving all odometry messages
    //! @param[in] msg - The ROS odometry message to take in.
    //! @param[in] stamp - The time stamp of the message
    //! @param[in] topicName - The topic name for the odometry message (only used for debug output)
    //! @param[in] poseCallbackData - Relevant static callback data for pose variables
    //! @param[in] twistCallbackData - Relevant static callback data for twist variables
    //!
    //! This method simply separates out the pose and twist data into two new messages, and passes them into their
    //! respective callbacks
    //!
    void odometryCallback(const nav_msgs::Odometry &msg, const hypha::Time &stamp, const std::string &topicName,
      const CallbackData &poseCallbackData, const CallbackData &twistCallbackData);

    //! @brief Callback method for receiving all pose messages
    //! @param[in] msg - The ROS stamped pose with covariance message to take in
    //! @param[in] stamp - The time stamp of the message
    //! @param[in] callbackData - Relevant static callback data
    //! @param[in] targetFrame - The target frame_id into which to transform the data
    //! @param[in] poseSourceFrame - The source frame_id from which to transform the data
    //! @param[in] imuData - Whether this data comes from an IMU
    //!
    void poseCallback(const geometry_msgs::PoseWithCovarianceStamped &msg,
                      const hypha::Time &stamp,
                      const CallbackData &callbackData,
                      const std::string &targetFrame,
                      const std::string &poseSourceFrame,
                      const bool imuData);

    //! @brief Callback method for manually setting/resetting the internal pose estimate
    //! @param[in] msg - The ROS stamped pose with covariance message to take in
    //! @param[in] stamp - The time stamp of the message
    //! @param[in] now - The time of the step
    //!
    void setPoseCallback(const geometry_msgs::PoseWithCovarianceStamped &msg,
                         const hypha::Time &stamp,
                         const hypha::Time &now);

    //! @brief Callback method for receiving all twist messages
    //! @param[in] msg - The ROS stamped twist with covariance message to take in.
    //! @param[in] stamp - The time stamp of the message
    //! @param[in] callbackData - Relevant static callback data
    //! @param[in] targetFrame - The target frame_id into which to transform the data
    //!
    void twistCallback(const geometry_msgs::TwistWithCovarianceStamped &msg,
                       const hypha::Time &stamp,
                       const CallbackData &callbackData,
                       const std::string &targetFrame);

    //! @brief Validates filter outputs for NaNs and Infinite values
    //! @param[out] message - The standard ROS odometry message to be validated
    //! @return true if the filter output is valid, false otherwise
    //!
    bool validateFilterOutput(const nav_msgs::Odometry &message);

  protected:
    //! @brief Clears measurement queue
    //!
    void clearMeasurementQueue();

    //! @brief Integrates the measurements of the step into the filter and sends the filtered state
    //!
    void periodicUpdate(const hypha::CycleTime &time);

    //! @brief What the measurement preparation reads of this node
    //!
    PreparationContext preparationContext();

    //! @brief Sends one transform on the tf output
    //!
    void sendTransform(const geometry_msgs::TransformStamped &transform);

    //! @brief Whether we invert the transform from the world_frame to the base_link_frame:
    //! from: world_frame (parent) -> base_link_frame (child) to  base_link_frame (parent) -> world_frame (child)
    //!
    //! @note: Only used if the tf output is set. If this is set to true, and
    //! the @p worldFrameId_ is equal to the @p mapFrameId_, the middle transform from mapFrameId_ to odomFrameId_
    //! will not be published as @p mapFrameId_ will be considered child of @p baseLinkFrameId_
    //!
    bool invertTransform_ = false;

    //! Whether we'll allow old measurements to cause a re-publication of the updated state
    bool permitCorrectedPublication_ = false;

    //! @brief By default, the filter predicts and corrects up to the time of the latest measurement. If this is set
    //! to true, the filter does the same, but then also predicts up to the current time step.
    //!
    bool predictToCurrentTime_ = false;

    //! @brief Whether to reset the filters when backwards jump in time is detected
    //!
    //! This is usually the case when logs are being used and a jump in the logi
    //! is done or if a log files restarts from the beginning.
    //!
    bool resetOnTimeJump_ = false;

    //! @brief Whether or not we're in 2D mode
    //!
    //! If this is true, the filter binds all 3D variables (Z,
    //! roll, pitch, and their respective velocities) to 0 for
    //! every measurement.
    //!
    bool twoDMode_ = false;

    //! @brief When true, do not print warnings for tf lookup failures.
    //!
    bool tfSilentFailure_ = false;

    //! @brief The frequency of the run loop
    //!
    double frequency_ = 30.0;

    //! @brief Whether to publish the diagnostics (print_diagnostics)
    //!
    bool printDiagnostics_ = true;

    //! @brief The diagnostics of the node, sent on the diagnostics output
    //!
    hypha::DiagnosticUpdater diagnosticUpdater_{diagnostics};

    //! @brief The limits of the rate of odometry/filtered: frequency_ - 2 and frequency_ + 2
    //!
    double minFrequency_ = 0.0;
    double maxFrequency_ = 0.0;

    //! @brief The rate of odometry/filtered, with print_diagnostics
    //!
    std::optional<hypha::HeaderlessTopicDiagnostic> freqDiag_;

    //! @brief What is the acceleration in Z due to gravity (m/s^2)? Default is +9.80665.
    //!
    double gravitationalAcc_ = 9.80665;

    //! @brief tf frame name for the robot's body frame
    //!
    std::string baseLinkFrameId_;

    //! @brief tf frame name for the robot's body frame
    //!
    //! When the final state is computed, we "override" the output transform and message to have this frame for its
    //! child_frame_id. This helps to enable disconnected TF trees when multiple EKF instances are being run.
    //!
    std::string baseLinkOutputFrameId_;

    //! @brief tf frame name for the robot's map (world-fixed) frame
    //!
    std::string mapFrameId_;

    //! @brief tf frame name for the robot's odometry (world-fixed) frame
    //!
    std::string odomFrameId_;

    //! @brief tf frame name that is the parent frame of the transform that this node will calculate and broadcast.
    //!
    std::string worldFrameId_;

    //! @brief What the measurement preparation remembers of each topic
    //!
    SensorMemory memory_;

    //! @brief Last time mark that time-differentiation is calculated
    //!
    hypha::Time lastDiffTime_;

    //! @brief Last record of filtered angular velocity
    //!
    tf2::Vector3 lastStateTwistRot_;

    //! @brief Calculated angular acceleration from time-differencing
    //!
    tf2::Vector3 angular_acceleration_;

    //! @brief Covariance of the calculated angular acceleration
    //!
    Eigen::MatrixXd angular_acceleration_cov_;

    //! @brief Message that contains our latest transform (i.e., state)
    //!
    //! We use the vehicle's latest state in a number of places, and often
    //! use it as a transform, so this is the most convenient variable to
    //! use as our global "current state" object
    //!
    geometry_msgs::TransformStamped worldBaseLinkTransMsg_;

    //! @brief The time of the most recent published state
    //!
    hypha::Time lastPublishedStamp_;

    //! @brief Store the last time set pose message was received
    //!
    //! If we receive a setPose message to reset the filter, we can get in
    //! strange situations wherein we process the pose reset, but then even
    //! after another spin cycle or two, we can get a new message with a time
    //! stamp that is *older* than the setPose message's time stamp. This means
    //! we have to check the message's time stamp against the lastSetPoseTime_.
    hypha::Time lastSetPoseTime_;

    //! @brief For future (or past) dating the world_frame->base_link_frame transform
    //!
    hypha::Duration tfTimeOffset_;

    //! @brief We process measurements by queueing them up in
    //! callbacks and processing them all at once within each
    //! iteration
    //!
    MeasurementQueue measurementQueue_;

    //! @brief Our filter
    //!
    Ekf filter_;
};

}  // namespace RobotLocalization

#endif  // ROBOT_LOCALIZATION_ROS_FILTER_H
