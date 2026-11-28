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

#ifndef ROBOT_STATE_PUBLISHER_H
#define ROBOT_STATE_PUBLISHER_H

#include <hypha/hypha.h>

#include <geometry_msgs/TransformStamped.h>

#include <map>
#include <string>
#include <vector>

#include "robot_state_publisher/urdf_model.h"

namespace robot_state_publisher {

/// The segment of one joint of the tree: the pose of @p tip in @p root as a function of the
/// joint position (upstream: `SegmentPair`, with a `KDL::Segment`).
struct SegmentPair
{
  Joint       joint;
  std::string root, tip;
};

/// Replicate behavior of tf 1 tf_prefix: a frame that begins with a slash is not prefixed and
/// loses that slash; a prefix loses its first slash and is joined to the frame with one.
std::string prefix_frame(const std::string& tf_prefix, const std::string& frame);

/**
 * The transforms of the tree: what upstream's `RobotStatePublisher` computes. It sends
 * nothing; JointStateListener puts what it returns on /tf and /tf_static.
 */
class RobotStatePublisher
{
public:
  /** Constructor
   * \param model The kinematic model of a robot (upstream: the KDL tree and the urdf model)
   */
  explicit RobotStatePublisher(const UrdfModel& model);

  /** The transforms of the moving joints (upstream: `publishTransforms`)
   * \param joint_positions A map of joint names and joint positions.
   * \param stamp The time at which the joint positions were recorded
   * \param tf_prefix The prefix of the frame names
   */
  std::vector<geometry_msgs::TransformStamped> transforms(
    const std::map<std::string, double>& joint_positions, const hypha_msgs::RosTime& stamp,
    const std::string& tf_prefix) const;

  /** The transforms of the fixed joints, one per segment (upstream: `publishFixedTransforms`) */
  std::vector<geometry_msgs::TransformStamped> fixedTransforms(
    const hypha_msgs::RosTime& stamp, const std::string& tf_prefix) const;

  const UrdfModel& model() const
  {
    return this->model_;
  }

  /// The joints that move a segment, by joint name.
  const std::map<std::string, SegmentPair>& movingSegments() const
  {
    return this->segments_;
  }

  /// The joints that fix a segment, by joint name.
  const std::map<std::string, SegmentPair>& fixedSegments() const
  {
    return this->segments_fixed_;
  }

private:
  UrdfModel                          model_;
  std::map<std::string, SegmentPair> segments_, segments_fixed_;
};

}  // namespace robot_state_publisher

#endif
