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

#include "robot_localization/ros_filter_utilities.h"

#include <hypha_log/hypha_log.h>

#include <string>

HYPHA_LOG_MODULE_INIT("robot_localization")

namespace RobotLocalization
{
namespace RosFilterUtilities
{

  bool lookupTransformSafe(const hypha::Transforms &transforms,
                           const std::string &targetFrame,
                           const std::string &sourceFrame,
                           const hypha::Time &time,
                           tf2::Transform &targetFrameTrans,
                           const bool silent)
  {
    bool retVal = true;

    // Transforming from a frame id to itself is the identity. Upstream tries the lookup first
    // and falls back to the identity, because the lookup can fail when the tf tree isn't being
    // broadcast (e.g., for some bag files). Here the identity comes first: a lookup of a step
    // run without a bus throws, and the answer is the same.
    if (targetFrame == sourceFrame)
    {
      targetFrameTrans.setIdentity();
      return retVal;
    }

    // First try to transform the data at the requested time
    const auto found = transforms.lookup(targetFrame, sourceFrame, time);
    if (found.has_value())
    {
      tf2::fromMsg(found->transform, targetFrameTrans);
    }
    else
    {
      // The issue might be that the transforms that are available are not close
      // enough temporally to be used. In that case, just use the latest available
      // transform and warn the user.
      const auto latest = transforms.lookupLatest(targetFrame, sourceFrame);
      if (latest.has_value())
      {
        tf2::fromMsg(latest->transform, targetFrameTrans);

        if (!silent)
        {
          HYPHA_LOG_WARN_THROTTLE(2.0, "Transform from {} to {} was unavailable for the time requested ({}). "
                                       "Using latest instead.",
                                  sourceFrame, targetFrame, hypha::name(found.error()));
        }
      }
      else
      {
        if (!silent)
        {
          HYPHA_LOG_WARN_THROTTLE(2.0, "Could not obtain transform from {} to {}. Error was {}",
                                  sourceFrame, targetFrame, hypha::name(latest.error()));
        }

        retVal = false;
      }
    }

    return retVal;
  }

  void quatToRPY(const tf2::Quaternion &quat, double &roll, double &pitch, double &yaw)
  {
    tf2::Matrix3x3 orTmp(quat);
    orTmp.getRPY(roll, pitch, yaw);
  }

  geometry_msgs::TransformStamped invertTF(const geometry_msgs::TransformStamped& input)
  {
    auto output = input;
    tf2::Transform inputTransform;
    tf2::fromMsg(input.transform, inputTransform);
    output.header.frame_id = input.child_frame_id;
    output.child_frame_id = input.header.frame_id;
    output.transform = tf2::toMsg(inputTransform.inverse());
    return output;
  }

}  // namespace RosFilterUtilities
}  // namespace RobotLocalization
