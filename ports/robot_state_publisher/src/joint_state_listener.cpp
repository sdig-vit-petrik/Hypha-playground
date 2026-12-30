/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the Willow Garage nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

/* Author: Wim Meeussen */

#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <map>
#include <string>

#include "robot_state_publisher/joint_state_listener.h"

HYPHA_LOG_MODULE_INIT("robot_state_publisher")

using namespace robot_state_publisher;

namespace {

UrdfModel loadModel(const std::string& path)
{
  try {
    return UrdfModel::load(path);
  } catch (const UrdfError& error) {
    throw hypha::ConfigError(std::string("robot_state_publisher: ") + error.what());
  }
}

/// upstream: n_tilde.param("listener_queue_size", ..., 1)
int64_t listenerQueueSize()
{
  return hypha::config().optional<int64_t>("listener_queue_size", 1, hypha::constraints::range(1, 32));
}

/// The largest message of /tf and /tf_static, in serialized bytes: every transform of the tree
/// in one. A step sends no more than that on either topic, so the pool of the topic is sized
/// by it and not by the growable default.
uint64_t payloadBound(const RobotStatePublisher& publisher, const std::string& tf_prefix)
{
  tf2_msgs::TFMessage all;
  all.transforms = publisher.fixedTransforms({}, tf_prefix);
  std::map<std::string, double> positions;
  for (const auto& segment : publisher.movingSegments()) {
    positions.emplace(segment.first, 0.0);
  }
  const auto moving = publisher.transforms(positions, {}, tf_prefix);
  all.transforms.insert(all.transforms.end(), moving.begin(), moving.end());
  return hypha::serializedSize(all);
}

hypha::Duration publishInterval()
{
  // set publish frequency
  const double publish_freq = hypha::config().optional<double>(
    "publish_frequency", 50.0);
  return hypha::Duration::fromSeconds(1.0 / std::max(publish_freq, 1.0));
}

}  // namespace

JointStateListener::JointStateListener()
  : JointStateListener(loadModel(hypha::config().path("urdf_file")))
{
}

JointStateListener::JointStateListener(const UrdfModel& model)
  : state_publisher_(model),
    // upstream: the parameter tf_prefix
    tf_prefix_(hypha::config().optional<std::string>("tf_prefix", std::string())),
    joint_states(
      *this, "joint_states", hypha::advisory,
      // ROS queue_size 1 keeps the newest message; a longer queue keeps them all
      hypha::newestOnly(listenerQueueSize() == 1),
      hypha::perStep(static_cast<uint32_t>(listenerQueueSize()))),
    tf(*this, "tf", hypha::perStep(2),
       hypha::maxPayloadDynamic(payloadBound(state_publisher_, tf_prefix_))),
    tf_static(
      *this, "tf_static", hypha::latched,
      hypha::maxPayloadDynamic(payloadBound(state_publisher_, tf_prefix_))),
    publish_interval_(publishInterval()),
    // set whether to use the /tf_static latched static transform broadcaster
    use_tf_static_(hypha::config().optional<bool>("use_tf_static", true)),
    // ignore_timestamp_ == true, joins_states messages are accepted, no matter their timestamp
    ignore_timestamp_(hypha::config().optional<bool>("ignore_timestamp", false)),
    fixed_timer_(publish_interval_)
{
  for (const auto& [name, joint] : model.joints) {
    if (!joint.mimic.empty()) {
      mimic_.insert(std::make_pair(name, joint.mimic.front()));
    }
  }

  // subscribe to joint state, and step to publish the fixed joints
  this->setTrigger(joint_states);
}

void JointStateListener::publishFixedTransforms(const hypha::CycleTime& time)
{
  HYPHA_LOG_DEBUG("Publishing transforms for fixed joints");
  tf2_msgs::TFMessage message;
  if (use_tf_static_) {
    message.transforms = state_publisher_.fixedTransforms(time.stamp, tf_prefix_);
    if (!message.transforms.empty()) {
      tf_static.send(message);
    }
  }
  else {
    // the fixed transforms are published ahead of their time, as in upstream
    message.transforms = state_publisher_.fixedTransforms(
      hypha::toRosTime(time.now + hypha::Duration::fromSeconds(0.5)), tf_prefix_);
    if (!message.transforms.empty()) {
      tf.send(message);
    }
  }
}

hypha::State JointStateListener::step(const hypha::CycleTime& time)
{
  // trigger to publish fixed joints
  // if using static transform broadcaster, this will be a oneshot trigger and only run once
  if (use_tf_static_) {
    if (!static_published_) {
      static_published_ = true;
      publishFixedTransforms(time);
    }
  }
  else if (fixed_timer_.poll(time)) {
    publishFixedTransforms(time);
  }

  for (const sensor_msgs::JointState& state : joint_states.samples()) {
    callbackJointState(state, time.now);
  }
  return hypha::ready();
}

void JointStateListener::callbackJointState(const sensor_msgs::JointState& state, hypha::Time now)
{
  if (state.name.size() != state.position.size()) {
    if (state.position.empty()) {
      const int throttleSeconds = 300;
      HYPHA_LOG_WARN_THROTTLE(
        throttleSeconds,
        "Robot state publisher ignored a JointState message about joint(s) "
        "\"{}\"(,...) whose position member was empty. This message will "
        "not reappear for {} seconds.",
        state.name[0], throttleSeconds);
    } else {
      HYPHA_LOG_ERROR("Robot state publisher ignored an invalid JointState message");
    }
    return;
  }
  const std::optional<hypha::Time> stamp = hypha::fromRosTime(state.header.stamp);
  if (!stamp.has_value()) {
    HYPHA_LOG_ERROR_THROTTLE(10, "Robot state publisher ignored a JointState message with an invalid stamp");
    return;
  }

  // check if we moved backwards in time (e.g. when playing a bag file)
  if (last_callback_time_ > now) {
    // force re-publish of joint transforms
    HYPHA_LOG_WARN(
      "Moved backwards in time (probably because the clock was reset), re-publishing joint "
      "transforms!");
    last_publish_time_.clear();
  }
  const hypha::Duration warning_threshold = hypha::Duration::fromSeconds(30.0);
  if ((*stamp + warning_threshold) < now) {
    HYPHA_LOG_WARN_THROTTLE(
      10, "Received JointState is {} seconds old.",
      static_cast<double>((now - *stamp).nanos()) / 1e9);
  }
  last_callback_time_ = now;

  // determine least recently published joint
  hypha::Time last_published = now;
  for (size_t i = 0; i < state.name.size(); ++i) {
    hypha::Time t = last_publish_time_[state.name[i]];
    last_published = (t < last_published) ? t : last_published;
  }
  // note: if a joint was seen for the first time,
  //       then last_published is zero.

  // check if we need to publish
  if (ignore_timestamp_ || *stamp >= last_published + publish_interval_) {
    // get joint positions from state message
    std::map<std::string, double> joint_positions;
    for (size_t i = 0; i < state.name.size(); ++i) {
      joint_positions.insert(make_pair(state.name[i], state.position[i]));
    }

    for (MimicMap::iterator i = mimic_.begin(); i != mimic_.end(); i++) {
      if (joint_positions.find(i->second.joint_name) != joint_positions.end()) {
        double pos = joint_positions[i->second.joint_name] * i->second.multiplier + i->second.offset;
        joint_positions.insert(make_pair(i->first, pos));
      }
    }

    tf2_msgs::TFMessage message;
    message.transforms = state_publisher_.transforms(joint_positions, state.header.stamp, tf_prefix_);
    if (!message.transforms.empty()) {
      tf.send(message);
    }

    // store publish time in joint map
    for (size_t i = 0; i < state.name.size(); ++i) {
      last_publish_time_[state.name[i]] = *stamp;
    }
  }
}
