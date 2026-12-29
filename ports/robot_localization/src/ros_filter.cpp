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

#include "robot_localization/ros_filter.h"

#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <optional>
#include <string>
#include <utility>
#include <vector>

HYPHA_LOG_MODULE_INIT("robot_localization")

namespace RobotLocalization
{
  namespace
  {
    // The table [ports.inputs.<name>] of one input: its settings are keys of that table.
    hypha::ConfigView tableOf(const std::string &name)
    {
      return hypha::config("ports.inputs." + name);
    }

    // The names listed under @p key (odom_inputs, imu_inputs, pose_inputs or twist_inputs).
    std::vector<std::string> inputNames(const std::string &key)
    {
      return hypha::config().optional<std::vector<std::string>>(key).value_or(std::vector<std::string>());
    }

    // The queue_size of ROS 1: how many samples the input hands over in one step. At least the
    // input's rate over the frequency of the node, else the oldest samples are dropped (and counted).
    // 32 is the deepest queue of the default policy.
    hypha::PerStep perStepOf(const std::string &name)
    {
      return hypha::perStep(tableOf(name).required<uint32_t>("per_step", hypha::constraints::range(1, 32)));
    }

    // Loads fusion settings from the config file
    std::vector<int> loadUpdateConfig(const std::string &topicName)
    {
      const std::array<bool, STATE_SIZE> topicConfig =
        tableOf(topicName).required<std::array<bool, STATE_SIZE>>("config");
      std::vector<int> updateVector(STATE_SIZE, 0);

      for (int i = 0; i < STATE_SIZE; i++)
      {
        updateVector[i] = static_cast<int>(topicConfig[i]);
      }

      return updateVector;
    }

    // Determine if we want to integrate this sensor differentially or relatively
    void loadIntegrationMode(const std::string &topicName, bool &differential, bool &relative)
    {
      differential = tableOf(topicName).optional<bool>("differential", false);
      relative = tableOf(topicName).optional<bool>("relative", false);

      if (relative && differential)
      {
        HYPHA_LOG_WARN("Both {}.differential and {}.relative were set to true. Using differential mode.",
                       topicName, topicName);

        relative = false;
      }
    }

    // Check for a rejection threshold
    double loadRejectionThreshold(const std::string &topicName, const std::string &key)
    {
      return tableOf(topicName).optional<double>(key, std::numeric_limits<double>::max(),
                                                 hypha::constraints::positive());
    }

    // Load up a covariance matrix (from the parameter file): 15 x 15 numbers, row by row.
    std::optional<Eigen::MatrixXd> loadCovariance(const std::string &key)
    {
      const std::optional<std::array<double, STATE_SIZE * STATE_SIZE>> covarianceConfig =
        hypha::config().optional<std::array<double, STATE_SIZE * STATE_SIZE>>(key);
      if (!covarianceConfig.has_value())
      {
        return std::nullopt;
      }

      Eigen::MatrixXd covariance(STATE_SIZE, STATE_SIZE);
      covariance.setZero();

      int matSize = covariance.rows();

      for (int i = 0; i < matSize; i++)
      {
        for (int j = 0; j < matSize; j++)
        {
          covariance(i, j) = (*covarianceConfig)[matSize * i + j];
        }
      }

      return covariance;
    }

    // The time stamp of a message as framework time. A stamp that is no time (its nanoseconds are
    // a second or more) drops the message.
    template <typename Message>
    std::optional<hypha::Time> stampOf(const Message &msg, const std::string &topicName)
    {
      const std::optional<hypha::Time> stamp = hypha::fromRosTime(msg.header.stamp);
      if (!stamp.has_value())
      {
        HYPHA_LOG_WARN_THROTTLE(5.0, "The {} message has a time stamp that is no time; it is dropped", topicName);
      }
      return stamp;
    }

    int sumOf(const std::vector<int> &updateVec)
    {
      return std::accumulate(updateVec.begin(), updateVec.end(), 0);
    }

    // An input whose update variables are all false would have no use: upstream warned and did not subscribe.
    // Here the input is listed in the parameter file, so it is a configuration to refuse.
    void refuseUnusedInput(const std::string &topicName)
    {
      throw hypha::ConfigError("hypha: " + topicName + " is listed as an input, but all its update variables are false");
    }
  }  // namespace

  RosEkf::OdomInput::OdomInput(hypha::Cycle &cycle, const std::string &name) :
    name(name),
    port(cycle, name, perStepOf(name))
  {
    // Determine if we want to integrate this sensor differentially or relatively
    bool differential;
    bool relative;
    loadIntegrationMode(name, differential, relative);

    // Consider odometry transformation from the child_frame_id instead of the base_link_frame_id
    const bool pose_use_child_frame = tableOf(name).optional<bool>("pose_use_child_frame", false);

    // Check for pose rejection threshold
    double poseMahalanobisThresh = loadRejectionThreshold(name, "pose_rejection_threshold");

    // Check for twist rejection threshold
    double twistMahalanobisThresh = loadRejectionThreshold(name, "twist_rejection_threshold");

    // Now pull in its boolean update vector configuration. Create separate vectors for pose
    // and twist data, and then zero out the opposite values in each vector (no pose data in
    // the twist update vector and vice-versa).
    std::vector<int> updateVec = loadUpdateConfig(name);
    std::vector<int> poseUpdateVec = updateVec;
    std::fill(poseUpdateVec.begin() + POSITION_V_OFFSET, poseUpdateVec.begin() + POSITION_V_OFFSET + TWIST_SIZE, 0);
    std::vector<int> twistUpdateVec = updateVec;
    std::fill(twistUpdateVec.begin() + POSITION_OFFSET, twistUpdateVec.begin() + POSITION_OFFSET + POSE_SIZE, 0);

    int poseUpdateSum = sumOf(poseUpdateVec);
    int twistUpdateSum = sumOf(twistUpdateVec);

    if (poseUpdateSum + twistUpdateSum == 0)
    {
      refuseUnusedInput(name);
    }

    pose = CallbackData(name + "_pose", poseUpdateVec, poseUpdateSum, differential,
      relative, pose_use_child_frame, poseMahalanobisThresh);
    twist = CallbackData(name + "_twist", twistUpdateVec, twistUpdateSum, false, false,
      false, twistMahalanobisThresh);
  }

  RosEkf::ImuInput::ImuInput(hypha::Cycle &cycle, const std::string &name) :
    name(name),
    port(cycle, name, perStepOf(name))
  {
    // Determine if we want to integrate this sensor differentially or relatively
    bool differential;
    bool relative;
    loadIntegrationMode(name, differential, relative);

    // Check for pose rejection threshold
    double poseMahalanobisThresh = loadRejectionThreshold(name, "pose_rejection_threshold");

    // Check for angular velocity rejection threshold
    double twistMahalanobisThresh = loadRejectionThreshold(name, "twist_rejection_threshold");

    // Check for acceleration rejection threshold
    double accelMahalanobisThresh = loadRejectionThreshold(name, "linear_acceleration_rejection_threshold");

    const bool removeGravAcc = tableOf(name).optional<bool>("remove_gravitational_acceleration", false);

    // Now pull in its boolean update vector configuration and differential
    // update configuration (as this contains pose information)
    std::vector<int> updateVec = loadUpdateConfig(name);

    // sanity checks for update config settings
    std::vector<int> positionUpdateVec(updateVec.begin() + POSITION_OFFSET,
                                       updateVec.begin() + POSITION_OFFSET + POSITION_SIZE);
    int positionUpdateSum = sumOf(positionUpdateVec);
    if (positionUpdateSum > 0)
    {
      HYPHA_LOG_WARN("Warning: Some position entries in parameter {}.config are listed true, "
                     "but sensor_msgs/Imu contains no information about position", name);
    }
    std::vector<int> linearVelocityUpdateVec(updateVec.begin() + POSITION_V_OFFSET,
                                             updateVec.begin() + POSITION_V_OFFSET + LINEAR_VELOCITY_SIZE);
    int linearVelocityUpdateSum = sumOf(linearVelocityUpdateVec);
    if (linearVelocityUpdateSum > 0)
    {
      HYPHA_LOG_WARN("Warning: Some linear velocity entries in parameter {}.config are listed "
                     "true, but an sensor_msgs/Imu contains no information about linear velocities", name);
    }

    std::vector<int> poseUpdateVec = updateVec;
    // IMU message contains no information about position, filter everything except orientation
    std::fill(poseUpdateVec.begin() + POSITION_OFFSET,
              poseUpdateVec.begin() + POSITION_OFFSET + POSITION_SIZE,
              0);
    std::fill(poseUpdateVec.begin() + POSITION_V_OFFSET,
              poseUpdateVec.begin() + POSITION_V_OFFSET + TWIST_SIZE,
              0);
    std::fill(poseUpdateVec.begin() + POSITION_A_OFFSET,
              poseUpdateVec.begin() + POSITION_A_OFFSET + ACCELERATION_SIZE,
              0);

    std::vector<int> twistUpdateVec = updateVec;
    // IMU message contains no information about linear speeds, filter everything except angular velocity
    std::fill(twistUpdateVec.begin() + POSITION_OFFSET,
              twistUpdateVec.begin() + POSITION_OFFSET + POSE_SIZE,
              0);
    std::fill(twistUpdateVec.begin() + POSITION_V_OFFSET,
              twistUpdateVec.begin() + POSITION_V_OFFSET + LINEAR_VELOCITY_SIZE,
              0);
    std::fill(twistUpdateVec.begin() + POSITION_A_OFFSET,
              twistUpdateVec.begin() + POSITION_A_OFFSET + ACCELERATION_SIZE,
              0);

    std::vector<int> accelUpdateVec = updateVec;
    std::fill(accelUpdateVec.begin() + POSITION_OFFSET,
              accelUpdateVec.begin() + POSITION_OFFSET + POSE_SIZE,
              0);
    std::fill(accelUpdateVec.begin() + POSITION_V_OFFSET,
              accelUpdateVec.begin() + POSITION_V_OFFSET + TWIST_SIZE,
              0);

    int poseUpdateSum = sumOf(poseUpdateVec);
    int twistUpdateSum = sumOf(twistUpdateVec);
    int accelUpdateSum = sumOf(accelUpdateVec);

    if (poseUpdateSum + twistUpdateSum + accelUpdateSum == 0)
    {
      refuseUnusedInput(name);
    }

    pose = CallbackData(name + "_pose", poseUpdateVec, poseUpdateSum, differential,
      relative, false, poseMahalanobisThresh);
    twist = CallbackData(name + "_twist", twistUpdateVec, twistUpdateSum, differential,
      relative, false, twistMahalanobisThresh);
    accel = CallbackData(name + "_acceleration", accelUpdateVec, accelUpdateSum,
      differential, relative, false, accelMahalanobisThresh, removeGravAcc);
  }

  RosEkf::PoseInput::PoseInput(hypha::Cycle &cycle, const std::string &name) :
    name(name),
    port(cycle, name, perStepOf(name))
  {
    bool differential;
    bool relative;
    loadIntegrationMode(name, differential, relative);

    // Check for pose rejection threshold
    double poseMahalanobisThresh = loadRejectionThreshold(name, "rejection_threshold");

    // Pull in the sensor's config, zero out values that are invalid for the pose type
    std::vector<int> poseUpdateVec = loadUpdateConfig(name);
    std::fill(poseUpdateVec.begin() + POSITION_V_OFFSET,
              poseUpdateVec.begin() + POSITION_V_OFFSET + TWIST_SIZE,
              0);
    std::fill(poseUpdateVec.begin() + POSITION_A_OFFSET,
              poseUpdateVec.begin() + POSITION_A_OFFSET + ACCELERATION_SIZE,
              0);

    int poseUpdateSum = sumOf(poseUpdateVec);

    if (poseUpdateSum == 0)
    {
      refuseUnusedInput(name);
    }

    data = CallbackData(name, poseUpdateVec, poseUpdateSum, differential, relative,
      false, poseMahalanobisThresh);
  }

  RosEkf::TwistInput::TwistInput(hypha::Cycle &cycle, const std::string &name) :
    name(name),
    port(cycle, name, perStepOf(name))
  {
    // Check for twist rejection threshold
    double twistMahalanobisThresh = loadRejectionThreshold(name, "rejection_threshold");

    // Pull in the sensor's config, zero out values that are invalid for the twist type
    std::vector<int> twistUpdateVec = loadUpdateConfig(name);
    std::fill(twistUpdateVec.begin() + POSITION_OFFSET, twistUpdateVec.begin() + POSITION_OFFSET + POSE_SIZE, 0);

    int twistUpdateSum = sumOf(twistUpdateVec);

    if (twistUpdateSum == 0)
    {
      refuseUnusedInput(name);
    }

    data = CallbackData(name, twistUpdateVec, twistUpdateSum, false, false,
      false, twistMahalanobisThresh);
  }

  RosEkf::RosEkf() :
      filter_()
  {
    const hypha::ConfigView params = hypha::config();

    // Check for custom gravitational acceleration value
    gravitationalAcc_ = params.optional<double>("gravitational_acceleration", 9.80665, hypha::constraints::positive());

    // These params specify the name of the robot's body frame (typically
    // base_link) and odometry frame (typically odom)
    mapFrameId_ = params.optional<std::string>("map_frame", std::string("map"), hypha::constraints::nonempty());
    odomFrameId_ = params.optional<std::string>("odom_frame", std::string("odom"), hypha::constraints::nonempty());
    baseLinkFrameId_ = params.optional<std::string>("base_link_frame", std::string("base_link"),
                                                    hypha::constraints::nonempty());
    baseLinkOutputFrameId_ = params.optional<std::string>("base_link_frame_output", baseLinkFrameId_,
                                                          hypha::constraints::nonempty());

    /*
     * These parameters are designed to enforce compliance with REP-105:
     * http://www.ros.org/reps/rep-0105.html
     * When fusing absolute position data from sensors such as GPS, the state
     * estimate can undergo discrete jumps. According to REP-105, we want three
     * coordinate frames: map, odom, and base_link. The map frame can have
     * discontinuities, but is the frame with the most accurate position estimate
     * for the robot and should not suffer from drift. The odom frame drifts over
     * time, but is guaranteed to be continuous and is accurate enough for local
     * planning and navigation. The base_link frame is affixed to the robot. The
     * intention is that some odometry source broadcasts the odom->base_link
     * transform. The localization software should broadcast map->base_link.
     * However, tf does not allow multiple parents for a coordinate frame, so
     * we must *compute* map->base_link, but then use the existing odom->base_link
     * transform to compute *and broadcast* map->odom.
     *
     * The state estimation nodes in robot_localization therefore have two "modes."
     * If your world_frame parameter value matches the odom_frame parameter value,
     * then robot_localization will assume someone else is broadcasting a transform
     * from odom_frame->base_link_frame, and it will compute the
     * map_frame->odom_frame transform. Otherwise, it will simply compute the
     * odom_frame->base_link_frame transform.
     *
     * The default is the latter behavior (broadcast of odom->base_link).
     */
    worldFrameId_ = params.optional<std::string>("world_frame", odomFrameId_, hypha::constraints::nonempty());

    // Upstream only logged this as fatal and went on. A start with such frames is refused.
    if (mapFrameId_ == odomFrameId_ ||
        odomFrameId_ == baseLinkFrameId_ ||
        mapFrameId_ == baseLinkFrameId_ ||
        odomFrameId_ == baseLinkOutputFrameId_ ||
        mapFrameId_ == baseLinkOutputFrameId_)
    {
      throw hypha::ConfigError("hypha: Invalid frame configuration! The values for map_frame, odom_frame, "
                               "and base_link_frame must be unique. If using a base_link_frame_output values, it "
                               "must not match the map_frame or odom_frame.");
    }

    // tf_prefix has no counterpart (guide section 4): every frame id above is written in full.

    // Whether we should invert the transform before publishing:
    // word_frame->base_link_frame to base_link_frame->world_frame
    invertTransform_ = params.optional<bool>("invert_tf", false);

    // Whether we'll allow old measurements to cause a re-publication of the updated state
    permitCorrectedPublication_ = params.optional<bool>("permit_corrected_publication", false);

    // Transform future dating
    tfTimeOffset_ = hypha::Duration::fromSeconds(
      params.optional<double>("transform_time_offset", 0.0));

    // transform_timeout has no counterpart: a lookup of the step never waits, and a measurement
    // whose transform is not there is dropped.

    // Update frequency and sensor timeout
    frequency_ = params.required<double>("frequency", hypha::constraints::positive());
    double sensorTimeout = params.optional<double>("sensor_timeout", 1.0 / frequency_, hypha::constraints::positive());
    filter_.setSensorTimeout(sensorTimeout);

    // Set up the frequency diagnostic (the filter's own diagnostic task is not ported: UPSTREAM.md)
    printDiagnostics_ = params.optional<bool>("print_diagnostics", true);
    diagnosticUpdater_.setHardwareID("none");
    minFrequency_ = frequency_ - 2;
    maxFrequency_ = frequency_ + 2;
    if (printDiagnostics_)
    {
      freqDiag_.emplace("odometry/filtered", diagnosticUpdater_,
                        hypha::FrequencyStatusParam(&minFrequency_, &maxFrequency_, 0.1, 10));
    }

    // Determine if we're in 2D mode
    twoDMode_ = params.optional<bool>("two_d_mode", false);

    // Smoothing of lagged data (smooth_lagged_data, history_length) is not ported:
    // a measurement older than the filter's state is
    // integrated as it is, never re-ordered into a history. Asking for it refuses the start.
    if (params.optional<bool>("smooth_lagged_data", false))
    {
      throw hypha::ConfigError("hypha: smooth_lagged_data = true is not supported by this port");
    }

    // Wether we reset filter on jump back in time
    resetOnTimeJump_ = params.optional<bool>("reset_on_time_jump", false);

    predictToCurrentTime_ = params.optional<bool>("predict_to_current_time", false);

    // The control input (use_control and its keys, cmd_vel) is not ported: out of scope.

    filter_.setUseDynamicProcessNoiseCovariance(params.optional<bool>("dynamic_process_noise_covariance", false));

    if (const auto initialState = params.optional<std::array<double, STATE_SIZE>>("initial_state"))
    {
      Eigen::Map<const Eigen::VectorXd> eigenState(initialState->data(), initialState->size());
      filter_.setState(eigenState);
    }

    // Check if tf warnings should be suppressed
    tfSilentFailure_ = params.optional<bool>("silent_tf_failure", false);

    // The set_pose and enable services, and toggle, are not ported (issue #132). The set_pose topic is
    // the input set_pose of this node.

    // Init the last measurement time so we don't get a huge initial delta
    filter_.setLastMeasurementTime(hypha::now().seconds());

    // Now pull in each topic to which we want to subscribe: odomN, poseN, twistN and imuN, as listed.
    for (const std::string &name : inputNames("odom_inputs"))
    {
      odom_inputs.emplace_back(*this, name);
    }

    for (const std::string &name : inputNames("pose_inputs"))
    {
      pose_inputs.emplace_back(*this, name);
    }

    for (const std::string &name : inputNames("twist_inputs"))
    {
      twist_inputs.emplace_back(*this, name);
    }

    for (const std::string &name : inputNames("imu_inputs"))
    {
      imu_inputs.emplace_back(*this, name);
    }
    angular_acceleration_cov_.resize(ORIENTATION_SIZE, ORIENTATION_SIZE);
    angular_acceleration_cov_.setZero();

    // Load up the process noise covariance (from the parameter file)
    if (const std::optional<Eigen::MatrixXd> processNoiseCovariance = loadCovariance("process_noise_covariance"))
    {
      filter_.setProcessNoiseCovariance(*processNoiseCovariance);
    }

    // Load up the initial estimate error covariance (from the parameter file)
    if (const std::optional<Eigen::MatrixXd> initialEstimateErrorCovariance =
          loadCovariance("initial_estimate_covariance"))
    {
      filter_.setEstimateErrorCovariance(*initialEstimateErrorCovariance);
    }
  }

  void RosEkf::setup(hypha::Node &)
  {
    this->setRate(hypha::Hz(frequency_));
  }

  hypha::State RosEkf::step(const hypha::CycleTime &time)
  {
    // An input that is silent or never arrived hands over no sample. Upstream has no rule for it
    // besides the sensor_timeout of the filter, which predicts forward when nothing arrives
    // (integrateMeasurements): the step does the same, and the verdict of the input shows on ~/state.
    for (const geometry_msgs::PoseWithCovarianceStamped &msg : set_pose.samples())
    {
      if (const std::optional<hypha::Time> stamp = stampOf(msg, "set_pose"))
      {
        setPoseCallback(msg, *stamp, time.now);
      }
    }

    for (const OdomInput &input : odom_inputs)
    {
      for (const nav_msgs::Odometry &msg : input.port.samples())
      {
        if (const std::optional<hypha::Time> stamp = stampOf(msg, input.name))
        {
          odometryCallback(msg, *stamp, input.name, input.pose, input.twist);
        }
      }
    }

    for (const PoseInput &input : pose_inputs)
    {
      for (const geometry_msgs::PoseWithCovarianceStamped &msg : input.port.samples())
      {
        if (const std::optional<hypha::Time> stamp = stampOf(msg, input.name))
        {
          poseCallback(msg, *stamp, input.data, worldFrameId_, baseLinkFrameId_, false);
        }
      }
    }

    for (const TwistInput &input : twist_inputs)
    {
      for (const geometry_msgs::TwistWithCovarianceStamped &msg : input.port.samples())
      {
        if (const std::optional<hypha::Time> stamp = stampOf(msg, input.name))
        {
          twistCallback(msg, *stamp, input.data, baseLinkFrameId_);
        }
      }
    }

    for (const ImuInput &input : imu_inputs)
    {
      for (const sensor_msgs::Imu &msg : input.port.samples())
      {
        if (const std::optional<hypha::Time> stamp = stampOf(msg, input.name))
        {
          imuCallback(msg, *stamp, input.name, input.pose, input.twist, input.accel);
        }
      }
    }

    periodicUpdate(time);
    return filter_.getInitializedStatus() ? hypha::ready() : hypha::waiting("no measurement yet");
  }

  void RosEkf::reset()
  {
    // Get rid of any initial poses (pretend we've never had a measurement)
    memory_.initialMeasurements.clear();
    memory_.previousMeasurements.clear();
    memory_.previousMeasurementCovariances.clear();

    clearMeasurementQueue();

    // Also set the last set pose time, so we ignore all messages
    // that occur before it
    lastSetPoseTime_ = hypha::Time();

    // clear last message timestamp, so older messages will be accepted
    memory_.lastMessageTimes.clear();

    // reset filter to uninitialized state
    filter_.reset();
  }

  // @todo: Replace with AccelWithCovarianceStamped
  void RosEkf::accelerationCallback(const sensor_msgs::Imu &msg, const hypha::Time &stamp,
    const CallbackData &callbackData, const std::string &targetFrame)
  {
    // If we've just reset the filter, then we want to ignore any messages
    // that arrive with an older timestamp
    if (stamp <= lastSetPoseTime_)
    {
      return;
    }

    const std::string &topicName = callbackData.topicName_;

    if (memory_.lastMessageTimes.count(topicName) == 0)
    {
      memory_.lastMessageTimes.insert(std::pair<std::string, hypha::Time>(topicName, stamp));
    }

    // Make sure this message is newer than the last one
    if (stamp >= memory_.lastMessageTimes[topicName])
    {
      Eigen::VectorXd measurement(STATE_SIZE);
      Eigen::MatrixXd measurementCovariance(STATE_SIZE, STATE_SIZE);

      measurement.setZero();
      measurementCovariance.setZero();

      // Make sure we're actually updating at least one of these variables
      std::vector<int> updateVectorCorrected = callbackData.updateVector_;

      // Prepare the twist data for inclusion in the filter
      if (prepareAcceleration(preparationContext(), msg, stamp, targetFrame, callbackData.relative_,
            callbackData.removeGravitationalAcc_, updateVectorCorrected, measurement, measurementCovariance))
      {
        // Store the measurement. Add an "acceleration" suffix so we know what kind of measurement
        // we're dealing with when we debug the core filter logic.
        enqueueMeasurement(topicName,
                           measurement,
                           measurementCovariance,
                           updateVectorCorrected,
                           callbackData.rejectionThreshold_,
                           stamp);
      }

      memory_.lastMessageTimes[topicName] = stamp;
    }
    else if (resetOnTimeJump_ && hypha::isSimTime())
    {
      reset();
    }
    else
    {
      HYPHA_LOG_WARN_THROTTLE(5.0, "The {} message has a timestamp before that of the previous message received, "
                                   "this message will be ignored. This may indicate a bad timestamp. "
                                   "(message time: {})", topicName, stamp.seconds());
    }
  }

  void RosEkf::enqueueMeasurement(const std::string &topicName,
                                        const Eigen::VectorXd &measurement,
                                        const Eigen::MatrixXd &measurementCovariance,
                                        const std::vector<int> &updateVector,
                                        const double mahalanobisThresh,
                                        const hypha::Time &time)
  {
    MeasurementPtr meas = MeasurementPtr(new Measurement());

    meas->topicName_ = topicName;
    meas->measurement_ = measurement;
    meas->covariance_ = measurementCovariance;
    meas->updateVector_ = updateVector;
    meas->time_ = time.seconds();
    meas->mahalanobisThresh_ = mahalanobisThresh;
    measurementQueue_.push(meas);
  }

  bool RosEkf::getFilteredOdometryMessage(nav_msgs::Odometry &message)
  {
    // If the filter has received a measurement at some point...
    if (filter_.getInitializedStatus())
    {
      // Grab our current state and covariance estimates
      const Eigen::VectorXd &state = filter_.getState();
      const Eigen::MatrixXd &estimateErrorCovariance = filter_.getEstimateErrorCovariance();

      // Convert from roll, pitch, and yaw back to quaternion for
      // orientation values
      tf2::Quaternion quat;
      quat.setRPY(state(StateMemberRoll), state(StateMemberPitch), state(StateMemberYaw));

      // Fill out the message
      message.pose.pose.position.x = state(StateMemberX);
      message.pose.pose.position.y = state(StateMemberY);
      message.pose.pose.position.z = state(StateMemberZ);
      message.pose.pose.orientation.x = quat.x();
      message.pose.pose.orientation.y = quat.y();
      message.pose.pose.orientation.z = quat.z();
      message.pose.pose.orientation.w = quat.w();
      message.twist.twist.linear.x = state(StateMemberVx);
      message.twist.twist.linear.y = state(StateMemberVy);
      message.twist.twist.linear.z = state(StateMemberVz);
      message.twist.twist.angular.x = state(StateMemberVroll);
      message.twist.twist.angular.y = state(StateMemberVpitch);
      message.twist.twist.angular.z = state(StateMemberVyaw);

      // Our covariance matrix layout doesn't quite match
      for (size_t i = 0; i < POSE_SIZE; i++)
      {
        for (size_t j = 0; j < POSE_SIZE; j++)
        {
          message.pose.covariance[POSE_SIZE * i + j] = estimateErrorCovariance(i, j);
        }
      }

      // POSE_SIZE and TWIST_SIZE are currently the same size, but we can spare a few
      // cycles to be meticulous and not index a twist covariance array on the size of
      // a pose covariance array
      for (size_t i = 0; i < TWIST_SIZE; i++)
      {
        for (size_t j = 0; j < TWIST_SIZE; j++)
        {
          message.twist.covariance[TWIST_SIZE * i + j] =
              estimateErrorCovariance(i + POSITION_V_OFFSET, j + POSITION_V_OFFSET);
        }
      }

      message.header.stamp = hypha::toRosTime(hypha::Time::fromSeconds(filter_.getLastMeasurementTime()));
      message.header.frame_id = worldFrameId_;
      message.child_frame_id = baseLinkOutputFrameId_;
    }

    return filter_.getInitializedStatus();
  }

  bool RosEkf::getFilteredAccelMessage(geometry_msgs::AccelWithCovarianceStamped &message)
  {
    // If the filter has received a measurement at some point...
    if (filter_.getInitializedStatus())
    {
      // Grab our current state and covariance estimates
      const Eigen::VectorXd &state = filter_.getState();
      const Eigen::MatrixXd &estimateErrorCovariance = filter_.getEstimateErrorCovariance();

      //! Fill out the accel_msg
      message.accel.accel.linear.x = state(StateMemberAx);
      message.accel.accel.linear.y = state(StateMemberAy);
      message.accel.accel.linear.z = state(StateMemberAz);
      message.accel.accel.angular.x = angular_acceleration_.x();
      message.accel.accel.angular.y = angular_acceleration_.y();
      message.accel.accel.angular.z = angular_acceleration_.z();
      // Fill the covariance (only the left-upper matrix since we are not estimating
      // the rotational accelerations arround the axes
      for (size_t i = 0; i < ACCELERATION_SIZE; i++)
      {
        for (size_t j = 0; j < ACCELERATION_SIZE; j++)
        {
          // We use the POSE_SIZE since the accel cov matrix of ROS is 6x6
          message.accel.covariance[POSE_SIZE * i + j] =
              estimateErrorCovariance(i + POSITION_A_OFFSET, j + POSITION_A_OFFSET);
        }
      }
      for (size_t i = ACCELERATION_SIZE; i < POSE_SIZE; i++)
      {
        for (size_t j = ACCELERATION_SIZE; j < POSE_SIZE; j++)
        {
          // fill out the angular portion. We assume the linear and angular portions are independent.
          message.accel.covariance[POSE_SIZE * i + j] =
              angular_acceleration_cov_(i - ACCELERATION_SIZE, j - ACCELERATION_SIZE);
        }
      }

      // Fill header information
      message.header.stamp = hypha::toRosTime(hypha::Time::fromSeconds(filter_.getLastMeasurementTime()));
      message.header.frame_id = baseLinkOutputFrameId_;
    }

    return filter_.getInitializedStatus();
  }

  void RosEkf::imuCallback(const sensor_msgs::Imu &msg,
                                 const hypha::Time &stamp,
                                 const std::string &topicName,
                                 const CallbackData &poseCallbackData,
                                 const CallbackData &twistCallbackData,
                                 const CallbackData &accelCallbackData)
  {
    // If we've just reset the filter, then we want to ignore any messages
    // that arrive with an older timestamp
    if (stamp <= lastSetPoseTime_)
    {
      HYPHA_LOG_WARN_THROTTLE(5.0, "The {} message has a timestamp equal to or before the last filter reset, "
                                   "this message will be ignored. This may indicate an empty or bad timestamp. "
                                   "(message time: {})", topicName, stamp.seconds());

      return;
    }

    // As with the odometry message, we can separate out the pose- and twist-related variables
    // in the IMU message and pass them to the pose and twist callbacks (filters)
    if (poseCallbackData.updateSum_ > 0)
    {
      // Per the IMU message specification, if the IMU does not provide orientation,
      // then its first covariance value should be set to -1, and we should ignore
      // that portion of the message. robot_localization allows users to explicitly
      // ignore data using its parameters, but we should also be compliant with
      // message specs.
      if (::fabs(msg.orientation_covariance[0] + 1) < 1e-9)
      {
        // Received IMU message with -1 as its first covariance value for orientation.
        // Ignoring orientation...
      }
      else
      {
        // Extract the pose (orientation) data, pass it to its filter
        geometry_msgs::PoseWithCovarianceStamped pose;
        pose.header = msg.header;
        pose.pose.pose.orientation = msg.orientation;

        // Copy the covariance for roll, pitch, and yaw
        for (size_t i = 0; i < ORIENTATION_SIZE; i++)
        {
          for (size_t j = 0; j < ORIENTATION_SIZE; j++)
          {
            pose.pose.covariance[POSE_SIZE * (i + ORIENTATION_SIZE) + (j + ORIENTATION_SIZE)] =
                msg.orientation_covariance[ORIENTATION_SIZE * i + j];
          }
        }

        // IMU data gets handled a bit differently, since the message is ambiguous and has only a single frame_id,
        // even though the data in it is reported in two different frames. As we assume users will specify a base_link
        // to imu transform, we make the target and child frame baseLinkFrameId_ and tell the poseCallback that it is
        // working with IMU data. This will cause it to apply different logic to the data.
        poseCallback(pose, stamp, poseCallbackData, baseLinkFrameId_,
                     baseLinkFrameId_, true);
      }
    }

    if (twistCallbackData.updateSum_ > 0)
    {
      // Ignore rotational velocity if the first covariance value is -1
      if (::fabs(msg.angular_velocity_covariance[0] + 1) < 1e-9)
      {
        // Received IMU message with -1 as its first covariance value for angular
        // velocity. Ignoring angular velocity...
      }
      else
      {
        // Repeat for velocity
        geometry_msgs::TwistWithCovarianceStamped twist;
        twist.header = msg.header;
        twist.twist.twist.angular = msg.angular_velocity;

        // Copy the covariance
        for (size_t i = 0; i < ORIENTATION_SIZE; i++)
        {
          for (size_t j = 0; j < ORIENTATION_SIZE; j++)
          {
            twist.twist.covariance[TWIST_SIZE * (i + ORIENTATION_SIZE) + (j + ORIENTATION_SIZE)] =
              msg.angular_velocity_covariance[ORIENTATION_SIZE * i + j];
          }
        }

        twistCallback(twist, stamp, twistCallbackData, baseLinkFrameId_);
      }
    }

    if (accelCallbackData.updateSum_ > 0)
    {
      // Ignore linear acceleration if the first covariance value is -1
      if (::fabs(msg.linear_acceleration_covariance[0] + 1) < 1e-9)
      {
        // Received IMU message with -1 as its first covariance value for linear
        // acceleration. Ignoring linear acceleration...
      }
      else
      {
        // Pass the message on
        accelerationCallback(msg, stamp, accelCallbackData, baseLinkFrameId_);
      }
    }
  }

  void RosEkf::integrateMeasurements(const hypha::Time &currentTime)
  {
    const double currentTimeSec = currentTime.seconds();

    bool predictToCurrentTime = predictToCurrentTime_;

    // If we have any measurements in the queue, process them
    if (!measurementQueue_.empty())
    {
      while (!measurementQueue_.empty())
      {
        MeasurementPtr measurement = measurementQueue_.top();

        // If we've reached a measurement that has a time later than now, it should wait until a future iteration.
        // Since measurements are stored in a priority queue, all remaining measurements will be in the future.
        if (measurement->time_ > currentTime.seconds())
        {
          break;
        }

        measurementQueue_.pop();

        // This will call predict and, if necessary, correct
        filter_.processMeasurement(*(measurement.get()));
      }
    }
    else if (filter_.getInitializedStatus())
    {
      // In the event that we don't get any measurements for a long time,
      // we still need to continue to estimate our state. Therefore, we
      // should project the state forward here.
      double lastUpdateDelta = currentTimeSec - filter_.getLastMeasurementTime();

      // If we get a large delta, then continuously predict until
      if (lastUpdateDelta >= filter_.getSensorTimeout())
      {
        predictToCurrentTime = true;
      }
    }

    if (filter_.getInitializedStatus() && predictToCurrentTime)
    {
      double lastUpdateDelta = currentTimeSec - filter_.getLastMeasurementTime();

      filter_.validateDelta(lastUpdateDelta);
      filter_.predict(currentTimeSec, lastUpdateDelta);

      // Update the last measurement time and last update time
      filter_.setLastMeasurementTime(filter_.getLastMeasurementTime() + lastUpdateDelta);
    }
  }

  void RosEkf::differentiateMeasurements(const hypha::Time &currentTime)
  {
    if (filter_.getInitializedStatus())
    {
      const double dt = (currentTime - lastDiffTime_).seconds();
      const Eigen::VectorXd &state = filter_.getState();
      // Specific to angular acceleration for now...
      tf2::Vector3 newStateTwistRot(state(StateMemberVroll),
                                    state(StateMemberVpitch),
                                    state(StateMemberVyaw));
      angular_acceleration_ = (newStateTwistRot - lastStateTwistRot_)/dt;
      const Eigen::MatrixXd &cov = filter_.getEstimateErrorCovariance();
      for (size_t i = 0; i < 3; i ++)
      {
        for (size_t j = 0; j < 3; j ++)
        {
          angular_acceleration_cov_(i, j) = cov(i+ORIENTATION_V_OFFSET, j+ORIENTATION_V_OFFSET)
                                              * 2. / (dt * dt);
        }
      }
      lastStateTwistRot_ = newStateTwistRot;
      lastDiffTime_ = currentTime;
    }
  }

  void RosEkf::odometryCallback(const nav_msgs::Odometry &msg, const hypha::Time &stamp,
    const std::string &topicName, const CallbackData &poseCallbackData, const CallbackData &twistCallbackData)
  {
    // If we've just reset the filter, then we want to ignore any messages
    // that arrive with an older timestamp
    if (stamp <= lastSetPoseTime_)
    {
      HYPHA_LOG_WARN_THROTTLE(5.0, "The {} message has a timestamp equal to or before the last filter reset, "
                                   "this message will be ignored. This may indicate an empty or bad timestamp. "
                                   "(message time: {})", topicName, stamp.seconds());

      return;
    }

    if (poseCallbackData.updateSum_ > 0)
    {
      // Grab the pose portion of the message and pass it to the poseCallback
      geometry_msgs::PoseWithCovarianceStamped pose;
      pose.header = msg.header;
      pose.pose = msg.pose;  // Entire pose object, also copies covariance

      if (poseCallbackData.pose_use_child_frame_)
      {
        poseCallback(pose, stamp, poseCallbackData, worldFrameId_, msg.child_frame_id, false);
      }
      else
      {
        poseCallback(pose, stamp, poseCallbackData, worldFrameId_, baseLinkFrameId_, false);
      }
    }

    if (twistCallbackData.updateSum_ > 0)
    {
      // Grab the twist portion of the message and pass it to the twistCallback
      geometry_msgs::TwistWithCovarianceStamped twist;
      twist.header = msg.header;
      twist.header.frame_id = msg.child_frame_id;
      twist.twist = msg.twist;  // Entire twist object, also copies covariance

      twistCallback(twist, stamp, twistCallbackData, baseLinkFrameId_);
    }
  }

  void RosEkf::poseCallback(const geometry_msgs::PoseWithCovarianceStamped &msg,
                                  const hypha::Time &stamp,
                                  const CallbackData &callbackData,
                                  const std::string &targetFrame,
                                  const std::string &poseSourceFrame,
                                  const bool imuData)
  {
    const std::string &topicName = callbackData.topicName_;

    // If we've just reset the filter, then we want to ignore any messages
    // that arrive with an older timestamp
    if (stamp <= lastSetPoseTime_)
    {
      HYPHA_LOG_WARN_THROTTLE(5.0, "The {} message has a timestamp equal to or before the last filter reset, "
                                   "this message will be ignored. This may indicate an empty or bad timestamp. "
                                   "(message time: {})", topicName, stamp.seconds());
      return;
    }

    // Put the initial value in the lastMessagTimes_ for this variable if it's empty
    if (memory_.lastMessageTimes.count(topicName) == 0)
    {
      memory_.lastMessageTimes.insert(std::pair<std::string, hypha::Time>(topicName, stamp));
    }

    // Make sure this message is newer than the last one
    if (stamp >= memory_.lastMessageTimes[topicName])
    {
      Eigen::VectorXd measurement(STATE_SIZE);
      Eigen::MatrixXd measurementCovariance(STATE_SIZE, STATE_SIZE);

      measurement.setZero();
      measurementCovariance.setZero();

      // Make sure we're actually updating at least one of these variables
      std::vector<int> updateVectorCorrected = callbackData.updateVector_;

      // Prepare the pose data for inclusion in the filter
      if (preparePose(preparationContext(),
                      msg,
                      stamp,
                      topicName,
                      targetFrame,
                      poseSourceFrame,
                      callbackData.differential_,
                      callbackData.relative_,
                      imuData,
                      updateVectorCorrected,
                      measurement,
                      measurementCovariance))
      {
        // Store the measurement. Add a "pose" suffix so we know what kind of measurement
        // we're dealing with when we debug the core filter logic.
        enqueueMeasurement(topicName,
                           measurement,
                           measurementCovariance,
                           updateVectorCorrected,
                           callbackData.rejectionThreshold_,
                           stamp);
      }

      memory_.lastMessageTimes[topicName] = stamp;
    }
    else if (resetOnTimeJump_ && hypha::isSimTime())
    {
      reset();
    }
    else
    {
      HYPHA_LOG_WARN_THROTTLE(5.0, "The {} message has a timestamp before that of the previous message received, "
                                   "this message will be ignored. This may indicate a bad timestamp. "
                                   "(message time: {})", topicName, stamp.seconds());
    }
  }

  void RosEkf::periodicUpdate(const hypha::CycleTime &time)
  {
    // The filter is always enabled and always processing: the enable and toggle services are not
    // ported (issue #132).
    hypha::Time curTime = time.now;

    // Now we'll integrate any measurements we've received, and update angular acceleration.
    integrateMeasurements(curTime);
    differentiateMeasurements(curTime);

    // Get latest state and publish it
    nav_msgs::Odometry filteredPosition;

    bool corrected_data = false;

    if (getFilteredOdometryMessage(filteredPosition))
    {
      const hypha::Time filteredStamp = hypha::Time::fromSeconds(filter_.getLastMeasurementTime());

      worldBaseLinkTransMsg_.transform = tf2::toMsg(tf2::Transform::getIdentity());
      worldBaseLinkTransMsg_.header.stamp = hypha::toRosTime(filteredStamp + tfTimeOffset_);
      worldBaseLinkTransMsg_.header.frame_id = filteredPosition.header.frame_id;
      worldBaseLinkTransMsg_.child_frame_id = filteredPosition.child_frame_id;

      worldBaseLinkTransMsg_.transform.translation.x = filteredPosition.pose.pose.position.x;
      worldBaseLinkTransMsg_.transform.translation.y = filteredPosition.pose.pose.position.y;
      worldBaseLinkTransMsg_.transform.translation.z = filteredPosition.pose.pose.position.z;
      worldBaseLinkTransMsg_.transform.rotation = filteredPosition.pose.pose.orientation;

      // the filteredPosition is the message containing the state and covariances: nav_msgs Odometry

      if (!validateFilterOutput(filteredPosition))
      {
        HYPHA_LOG_ERROR("Critical Error, NaNs were detected in the output state of the filter."
                        " This was likely due to poorly conditioned process, noise, or sensor covariances.");
      }

      // If we're trying to publish with the same time stamp, it means that we had a measurement get inserted into the
      // filter history, and our state estimate was updated after it was already published. As of ROS Noetic, TF2 will
      // issue warnings whenever this occurs, so we make this behavior optional.
      // Just for safety, we also check for the condition where the last published stamp is *later* than this stamp.
      // This should never happen, but we should handle the case anyway.
      corrected_data = (!permitCorrectedPublication_ && lastPublishedStamp_ >= filteredStamp);

      // If the worldFrameId_ is the odomFrameId_ frame, then we can just send the transform. If the
      // worldFrameId_ is the mapFrameId_ frame, we'll have some work to do.
      if (tf.enabled() && !corrected_data)
      {
        if (invertTransform_ || filteredPosition.header.frame_id == odomFrameId_)
        {
          sendTransform(
            invertTransform_ ? RosFilterUtilities::invertTF(worldBaseLinkTransMsg_) : worldBaseLinkTransMsg_);
        }
        else if (filteredPosition.header.frame_id == mapFrameId_)
        {
          /*
           * First, see these two references:
           * http://wiki.ros.org/tf/Overview/Using%20Published%20Transforms#lookupTransform
           * http://wiki.ros.org/geometry/CoordinateFrameConventions#Transform_Direction
           * We have a transform from mapFrameId_->baseLinkFrameId_, but it would actually transform
           * a given pose from baseLinkFrameId_->mapFrameId_. We then used lookupTransform, whose
           * first two arguments are target frame and source frame, to get a transform from
           * baseLinkFrameId_->odomFrameId_. However, this transform would actually transform data
           * from odomFrameId_->baseLinkFrameId_. Now imagine that we have a position in the
           * mapFrameId_ frame. First, we multiply it by the inverse of the
           * mapFrameId_->baseLinkFrameId, which will transform that data from mapFrameId_ to
           * baseLinkFrameId_. Now we want to go from baseLinkFrameId_->odomFrameId_, but the
           * transform we have takes data from odomFrameId_->baseLinkFrameId_, so we need its
           * inverse as well. We have now transformed our data from mapFrameId_ to odomFrameId_.
           * However, if we want other users to be able to do the same, we need to broadcast
           * the inverse of that entire transform.
          */

          tf2::Transform baseLinkOdomTrans;
          if (RosFilterUtilities::lookupTransformSafe(
                transforms,
                baseLinkFrameId_,
                odomFrameId_,
                filteredStamp,
                baseLinkOdomTrans,
                tfSilentFailure_))
          {
            tf2::Transform worldBaseLinkTrans;
            tf2::fromMsg(worldBaseLinkTransMsg_.transform, worldBaseLinkTrans);

            tf2::Transform mapOdomTrans;
            mapOdomTrans.mult(worldBaseLinkTrans, baseLinkOdomTrans);

            geometry_msgs::TransformStamped mapOdomTransMsg;
            mapOdomTransMsg.transform = tf2::toMsg(mapOdomTrans);
            mapOdomTransMsg.header.stamp = hypha::toRosTime(filteredStamp + tfTimeOffset_);
            mapOdomTransMsg.header.frame_id = mapFrameId_;
            mapOdomTransMsg.child_frame_id = odomFrameId_;

            sendTransform(mapOdomTransMsg);
          }
          else
          {
            HYPHA_LOG_ERROR_THROTTLE(5.0, "Could not obtain transform from {}->{}", odomFrameId_, baseLinkFrameId_);
          }
        }
        else
        {
          HYPHA_LOG_ERROR("Odometry message frame_id was {}, expected {} or {}", filteredPosition.header.frame_id,
                          mapFrameId_, odomFrameId_);
        }
      }

      // Fire off the position and the transform
      if (!corrected_data)
      {
        odometry_filtered.send(filteredPosition);
      }

      // Retain the last published stamp so we can detect repeated transforms in future cycles
      lastPublishedStamp_ = filteredStamp;

      if (freqDiag_)
      {
        freqDiag_->tick();
      }
    }

    // Publish the acceleration if desired and filter is initialized
    geometry_msgs::AccelWithCovarianceStamped filteredAcceleration;
    if (accel_filtered.enabled() && getFilteredAccelMessage(filteredAcceleration) && !corrected_data)
    {
      accel_filtered.send(filteredAcceleration);
    }

    // The diagnostics, once a period; a time that went back (a bag played again) starts it again
    if (printDiagnostics_)
    {
      diagnosticUpdater_.update(curTime);
    }
  }

  void RosEkf::setPoseCallback(const geometry_msgs::PoseWithCovarianceStamped &msg, const hypha::Time &stamp,
                               const hypha::Time &now)
  {
    HYPHA_LOG_INFO("Received set_pose request for frame {} at {}", msg.header.frame_id, stamp.seconds());

    std::string topicName("setPose");

    // Get rid of any initial poses (pretend we've never had a measurement)
    memory_.initialMeasurements.clear();
    memory_.previousMeasurements.clear();
    memory_.previousMeasurementCovariances.clear();

    clearMeasurementQueue();

    // Also set the last set pose time, so we ignore all messages
    // that occur before it
    lastSetPoseTime_ = stamp;

    // Set the state vector to the reported pose
    Eigen::VectorXd measurement(STATE_SIZE);
    Eigen::MatrixXd measurementCovariance(STATE_SIZE, STATE_SIZE);
    std::vector<int> updateVector(STATE_SIZE, true);

    // We only measure pose variables, so initialize the vector to 0
    measurement.setZero();

    // Set this to the identity and let the message reset it
    measurementCovariance.setIdentity();
    measurementCovariance *= 1e-6;

    // Prepare the pose data (really just using this to transform it into the target frame).
    // Twist data is going to get zeroed out.
    // Since pose messages do not provide a child_frame_id, it defaults to baseLinkFrameId_
    preparePose(preparationContext(), msg, stamp, topicName, worldFrameId_, baseLinkFrameId_, false, false,
                false, updateVector, measurement, measurementCovariance);

    // For the state
    filter_.setState(measurement);
    filter_.setEstimateErrorCovariance(measurementCovariance);

    filter_.setLastMeasurementTime(now.seconds());
  }

  void RosEkf::twistCallback(const geometry_msgs::TwistWithCovarianceStamped &msg,
                                   const hypha::Time &stamp,
                                   const CallbackData &callbackData,
                                   const std::string &targetFrame)
  {
    const std::string &topicName = callbackData.topicName_;

    // If we've just reset the filter, then we want to ignore any messages
    // that arrive with an older timestamp
    if (stamp <= lastSetPoseTime_)
    {
      HYPHA_LOG_WARN_THROTTLE(5.0, "The {} message has a timestamp equal to or before the last filter reset, "
                                   "this message will be ignored. This may indicate an empty or bad timestamp. "
                                   "(message time: {})", topicName, stamp.seconds());
      return;
    }

    if (memory_.lastMessageTimes.count(topicName) == 0)
    {
      memory_.lastMessageTimes.insert(std::pair<std::string, hypha::Time>(topicName, stamp));
    }

    // Make sure this message is newer than the last one
    if (stamp >= memory_.lastMessageTimes[topicName])
    {
      Eigen::VectorXd measurement(STATE_SIZE);
      Eigen::MatrixXd measurementCovariance(STATE_SIZE, STATE_SIZE);

      measurement.setZero();
      measurementCovariance.setZero();

      // Make sure we're actually updating at least one of these variables
      std::vector<int> updateVectorCorrected = callbackData.updateVector_;

      // Prepare the twist data for inclusion in the filter
      if (prepareTwist(preparationContext(), msg, stamp, targetFrame, updateVectorCorrected, measurement,
            measurementCovariance))
      {
        // Store the measurement. Add a "twist" suffix so we know what kind of measurement
        // we're dealing with when we debug the core filter logic.
        enqueueMeasurement(topicName,
                           measurement,
                           measurementCovariance,
                           updateVectorCorrected,
                           callbackData.rejectionThreshold_,
                           stamp);
      }

      memory_.lastMessageTimes[topicName] = stamp;
    }
    else if (resetOnTimeJump_ && hypha::isSimTime())
    {
      reset();
    }
    else
    {
      HYPHA_LOG_WARN_THROTTLE(5.0, "The {} message has a timestamp before that of the previous message received, "
                                   "this message will be ignored. This may indicate a bad timestamp. "
                                   "(message time: {})", topicName, stamp.seconds());
    }
  }

  bool RosEkf::validateFilterOutput(const nav_msgs::Odometry &message)
  {
    return !std::isnan(message.pose.pose.position.x) && !std::isinf(message.pose.pose.position.x) &&
           !std::isnan(message.pose.pose.position.y) && !std::isinf(message.pose.pose.position.y) &&
           !std::isnan(message.pose.pose.position.z) && !std::isinf(message.pose.pose.position.z) &&
           !std::isnan(message.pose.pose.orientation.x) && !std::isinf(message.pose.pose.orientation.x) &&
           !std::isnan(message.pose.pose.orientation.y) && !std::isinf(message.pose.pose.orientation.y) &&
           !std::isnan(message.pose.pose.orientation.z) && !std::isinf(message.pose.pose.orientation.z) &&
           !std::isnan(message.pose.pose.orientation.w) && !std::isinf(message.pose.pose.orientation.w) &&
           !std::isnan(message.twist.twist.linear.x) && !std::isinf(message.twist.twist.linear.x) &&
           !std::isnan(message.twist.twist.linear.y) && !std::isinf(message.twist.twist.linear.y) &&
           !std::isnan(message.twist.twist.linear.z) && !std::isinf(message.twist.twist.linear.z) &&
           !std::isnan(message.twist.twist.angular.x) && !std::isinf(message.twist.twist.angular.x) &&
           !std::isnan(message.twist.twist.angular.y) && !std::isinf(message.twist.twist.angular.y) &&
           !std::isnan(message.twist.twist.angular.z) && !std::isinf(message.twist.twist.angular.z);
  }

  void RosEkf::clearMeasurementQueue()
  {
    while (!measurementQueue_.empty())
    {
      measurementQueue_.pop();
    }
    return;
  }

  PreparationContext RosEkf::preparationContext()
  {
    return PreparationContext{transforms, filter_.getState(), angular_acceleration_, baseLinkFrameId_,
                              worldFrameId_, twoDMode_, gravitationalAcc_, tfSilentFailure_, memory_};
  }

  void RosEkf::sendTransform(const geometry_msgs::TransformStamped &transform)
  {
    tf2_msgs::TFMessage message;
    message.transforms.push_back(transform);
    tf.send(message);
  }
}  // namespace RobotLocalization
