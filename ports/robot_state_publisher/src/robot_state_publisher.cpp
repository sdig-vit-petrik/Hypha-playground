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

#include "robot_state_publisher/robot_state_publisher.h"

HYPHA_LOG_MODULE_INIT("robot_state_publisher")

namespace robot_state_publisher {

namespace {

geometry_msgs::TransformStamped toTransform(
  const Pose& pose, const hypha_msgs::RosTime& stamp, const std::string& frame_id,
  const std::string& child_frame_id)
{
  geometry_msgs::TransformStamped transform;
  transform.header.stamp = stamp;
  transform.header.frame_id = frame_id;
  transform.child_frame_id = child_frame_id;
  transform.transform.translation.x = pose.position.x;
  transform.transform.translation.y = pose.position.y;
  transform.transform.translation.z = pose.position.z;
  transform.transform.rotation.x = pose.orientation.x;
  transform.transform.rotation.y = pose.orientation.y;
  transform.transform.rotation.z = pose.orientation.z;
  transform.transform.rotation.w = pose.orientation.w;
  return transform;
}

}  // namespace

RobotStatePublisher::RobotStatePublisher(const UrdfModel& model) : model_(model)
{
  // walk the tree and add segments to segments_
  for (const std::string& name : model.tree) {
    const Joint&      joint = model.joints.at(name);
    const SegmentPair s{joint, joint.parent_link, joint.child_link};
    if (joint.moves()) {
      segments_.insert(make_pair(joint.name, s));
    }
    else if (joint.type == JointType::Floating) {
      HYPHA_LOG_INFO(
        "Floating joint. Not adding segment from {} to {}. This TF can not be published based on "
        "joint_states info",
        s.root, s.tip);
    }
    else {
      segments_fixed_.insert(make_pair(joint.name, s));
    }
  }
}

// Replicate behavior of tf 1 tf_prefix
std::string prefix_frame(const std::string& tf_prefix, const std::string& frame)
{
  // If the frame begins with a slash, remove the first slash and don't add prefix at all
  if (frame.size() && frame[0] == '/') {
    return frame.substr(1);
  }

  std::string prefixed_frame;

  // If the prefix begins with a slash, remove it
  if (tf_prefix.size() && tf_prefix[0] == '/') {
    prefixed_frame = tf_prefix.substr(1);
  } else {
    prefixed_frame = tf_prefix;
  }

  // Add a slash after a non-empty prefix
  if (!tf_prefix.empty()) {
    prefixed_frame += '/';
  }

  prefixed_frame += frame;

  return prefixed_frame;
}

// the moving transforms
std::vector<geometry_msgs::TransformStamped> RobotStatePublisher::transforms(
  const std::map<std::string, double>& joint_positions, const hypha_msgs::RosTime& stamp,
  const std::string& tf_prefix) const
{
  std::vector<geometry_msgs::TransformStamped> tf_transforms;

  // loop over all joints
  for (std::map<std::string, double>::const_iterator jnt = joint_positions.begin();
       jnt != joint_positions.end(); jnt++) {
    std::map<std::string, SegmentPair>::const_iterator seg = segments_.find(jnt->first);
    if (seg != segments_.end()) {
      tf_transforms.push_back(toTransform(
        seg->second.joint.pose(jnt->second), stamp, prefix_frame(tf_prefix, seg->second.root),
        prefix_frame(tf_prefix, seg->second.tip)));
    }
    else {
      HYPHA_LOG_WARN_THROTTLE(
        10, "Joint state with name: \"{}\" was received but not found in URDF", jnt->first);
    }
  }
  return tf_transforms;
}

// the fixed transforms
std::vector<geometry_msgs::TransformStamped> RobotStatePublisher::fixedTransforms(
  const hypha_msgs::RosTime& stamp, const std::string& tf_prefix) const
{
  std::vector<geometry_msgs::TransformStamped> tf_transforms;

  // loop over all fixed segments
  for (std::map<std::string, SegmentPair>::const_iterator seg = segments_fixed_.begin();
       seg != segments_fixed_.end(); seg++) {
    tf_transforms.push_back(toTransform(
      seg->second.joint.pose(0), stamp, prefix_frame(tf_prefix, seg->second.root),
      prefix_frame(tf_prefix, seg->second.tip)));
  }
  return tf_transforms;
}

}  // namespace robot_state_publisher
