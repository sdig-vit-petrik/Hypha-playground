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

#ifndef ROBOT_LOCALIZATION_ROS_FILTER_UTILITIES_H
#define ROBOT_LOCALIZATION_ROS_FILTER_UTILITIES_H

#include <hypha/hypha.h>
#include <hypha/cycle_transforms.h>

#include <geometry_msgs/Quaternion.h>
#include <geometry_msgs/Transform.h>
#include <geometry_msgs/TransformStamped.h>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>

#include <string>

namespace tf2
{

// The three conversions of tf2_geometry_msgs that the logic calls, field by field. The
// ROS package is not part of the SDK, and tf2/convert.h uses the ROS time type (guide section 5).
inline void fromMsg(const geometry_msgs::Quaternion &in, tf2::Quaternion &out)
{
  out = tf2::Quaternion(in.x, in.y, in.z, in.w);
}

inline geometry_msgs::Quaternion toMsg(const tf2::Quaternion &in)
{
  geometry_msgs::Quaternion out;
  out.x = in.x();
  out.y = in.y();
  out.z = in.z();
  out.w = in.w();
  return out;
}

inline void fromMsg(const geometry_msgs::Transform &in, tf2::Transform &out)
{
  tf2::Quaternion rotation;
  fromMsg(in.rotation, rotation);
  out.setOrigin(tf2::Vector3(in.translation.x, in.translation.y, in.translation.z));
  out.setRotation(rotation);
}

inline geometry_msgs::Transform toMsg(const tf2::Transform &in)
{
  geometry_msgs::Transform out;
  out.translation.x = in.getOrigin().getX();
  out.translation.y = in.getOrigin().getY();
  out.translation.z = in.getOrigin().getZ();
  out.rotation = toMsg(in.getRotation());
  return out;
}

}  // namespace tf2

namespace RobotLocalization
{
namespace RosFilterUtilities
{

//! @brief Utility method for looking up a transform from the step's transform lookups
//! @param[in] transforms - The transform input of the cycle (it never waits)
//! @param[in] targetFrame - The target frame of the transform
//! @param[in] sourceFrame - The source frame of the transform
//! @param[in] time - The time of the transform
//! @param[out] targetFrameTrans - The resulting transform object
//! @param[in] silent - Whether or not we want to suppress warnings
//! @return true if the transform was found at the requested time or, failing that, the
//! latest one; false if neither is in the buffer
//!
bool lookupTransformSafe(const hypha::Transforms &transforms,
                         const std::string &targetFrame,
                         const std::string &sourceFrame,
                         const hypha::Time &time,
                         tf2::Transform &targetFrameTrans,
                         const bool silent = false);

//! @brief Utility method for converting quaternion to RPY
//! @param[in] quat - The quaternion to convert
//! @param[out] roll - The converted roll
//! @param[out] pitch - The converted pitch
//! @param[out] yaw - The converted yaw
//!
void quatToRPY(const tf2::Quaternion &quat, double &roll, double &pitch, double &yaw);

//! @brief Invert incoming tf
//! @param[in] input - Input transform
//! @return Inverted transform
//!
geometry_msgs::TransformStamped invertTF(const geometry_msgs::TransformStamped& input);

}  // namespace RosFilterUtilities
}  // namespace RobotLocalization

#endif  // ROBOT_LOCALIZATION_ROS_FILTER_UTILITIES_H
