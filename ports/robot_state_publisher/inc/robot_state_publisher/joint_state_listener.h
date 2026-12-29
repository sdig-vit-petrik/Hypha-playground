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

#ifndef JOINT_STATE_LISTENER_H
#define JOINT_STATE_LISTENER_H

#include <hypha/companions/cycle_timer.h>
#include <hypha/hypha.h>

#include <sensor_msgs/JointState.h>
#include <tf2_msgs/TFMessage.h>

#include <map>
#include <string>

#include "robot_state_publisher/robot_state_publisher.h"

namespace robot_state_publisher {

/// The mimic joints by name: `urdf::JointMimicSharedPtr` of upstream's MimicMap.
using MimicMap = std::map<std::string, Mimic>;

/**
 * The robot_state_publisher node: one cycle that steps on each sample of `joint_states`
 * (upstream: the subscription callback) and, when there is none, after the silence_ms of its
 * table (upstream: the timer of the fixed joints).
 *
 * - `tf_static`: the fixed joints, latched, once, in the first step (`use_tf_static`).
 * - `tf`: the moving joints of each JointState that is due; with `use_tf_static = false` also
 *   the fixed joints, every publish interval, stamped 0.5 s ahead.
 *
 * silence_ms of [ports.inputs.joint_states] is the fallback step: with `use_tf_static = false`
 * it must not exceed the publish interval, 1 / publish_frequency.
 */
class JointStateListener final : public hypha::CycleNode
{
  // before the outputs, whose payload bound is the size of the tree's transforms
  RobotStatePublisher state_publisher_;
  std::string         tf_prefix_;

public:
  /// The model of the URDF file `urdf_file` of the parameter file, as upstream reads
  /// `robot_description`. @throws hypha::ConfigError when it is not a URDF tree.
  JointStateListener();

  /// The parameters are read from the parameter file, as in upstream's `n_tilde.param(...)`.
  explicit JointStateListener(const UrdfModel& model);

  hypha::Arrivals<sensor_msgs::JointState> joint_states;
  hypha::Output<tf2_msgs::TFMessage>       tf;
  hypha::Output<tf2_msgs::TFMessage>       tf_static;

  hypha::State step(const hypha::CycleTime& time) override;

  bool usingTfStatic() const
  {
    return use_tf_static_;
  }

  const RobotStatePublisher& statePublisher() const
  {
    return state_publisher_;
  }

private:
  void callbackJointState(const sensor_msgs::JointState& state, hypha::Time now);
  void publishFixedTransforms(const hypha::CycleTime& time);

  MimicMap            mimic_;
  hypha::Duration     publish_interval_;
  bool                use_tf_static_;
  bool                ignore_timestamp_;

  hypha::companions::CycleTimer fixed_timer_;
  bool                             static_published_{false};
  hypha::Time                      last_callback_time_;
  std::map<std::string, hypha::Time> last_publish_time_;
};

}  // namespace robot_state_publisher

#endif
