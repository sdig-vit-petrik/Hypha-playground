/*********************************************************************
*
* Software License Agreement (BSD License)
*
*  Copyright (c) 2009, Willow Garage, Inc.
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
*   * Neither the name of Willow Garage, Inc. nor the names of its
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
*
* Author: Eitan Marder-Eppstein
*********************************************************************/
#ifndef BASE_LOCAL_PLANNER_GOAL_FUNCTIONS_H_
#define BASE_LOCAL_PLANNER_GOAL_FUNCTIONS_H_

#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Point.h>

#include <cmath>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include <angles/angles.h>
#include <costmap_2d/costmap_2d.h>

#include "move_base/transform.h"

// Upstream's goal functions, but publishPlan (a ros::Publisher: the node that owns the plan sends
// it). Where upstream took a tf2 buffer, these take a lookup of the transform of a frame in the
// global frame (FrameLookup).
namespace base_local_planner {

  /// Return the distance from the pose of the robot to the goal.
  double getGoalPositionDistance(const geometry_msgs::PoseStamped& global_pose, double goal_x, double goal_y);

  /// Return the shortest angle between the yaw of the robot and the goal's.
  double getGoalOrientationAngleDifference(const geometry_msgs::PoseStamped& global_pose, double goal_th);

  /**
   * @brief  Trim off parts of the global plan that are far enough behind the robot
   * @param global_pose The pose of the robot in the global frame
   * @param plan The plan to prune
   * @param global_plan Pruned in step with the plan
   */
  void prunePlan(const geometry_msgs::PoseStamped& global_pose, std::vector<geometry_msgs::PoseStamped>& plan, std::vector<geometry_msgs::PoseStamped>& global_plan);

  /// The transform of a frame in the global frame, or none: what the tf2 buffer was asked.
  using FrameLookup = std::function<std::optional<move_base::Transform>(const std::string& frame)>;

  /**
   * @brief  Take a global plan, transform the part of it near the robot (within half the costmap)
   *         into the global frame of the costmap
   * @param global_from_frame The transform of a frame (the plan's) in the global frame
   * @param global_plan The plan to take, in its own frame
   * @param global_robot_pose The pose of the robot in the global frame
   * @param costmap The costmap whose size the part is
   * @param global_frame The frame to transform the plan into
   * @param transformed_plan Will be set to the part of the plan
   * @return true when the plan could be taken: it has poses, and its frame is known
   */
  bool transformGlobalPlan(
      const FrameLookup& global_from_frame,
      const std::vector<geometry_msgs::PoseStamped>& global_plan,
      const geometry_msgs::PoseStamped& global_robot_pose,
      const costmap_2d::Costmap2D& costmap,
      const std::string& global_frame,
      std::vector<geometry_msgs::PoseStamped>& transformed_plan);

  /**
   * @brief  Get the goal pose of the plan (its last pose) in the global frame
   * @return true when the plan has poses and its frame is known
   */
  bool getGoalPose(const FrameLookup& global_from_frame,
      const std::vector<geometry_msgs::PoseStamped>& global_plan,
      const std::string& global_frame,
      geometry_msgs::PoseStamped &goal_pose);

  /**
   * @brief  Check if the goal pose has been achieved: the robot is within the tolerances of the
   *         position and of the orientation, and stopped
   */
  bool isGoalReached(const FrameLookup& global_from_frame,
      const std::vector<geometry_msgs::PoseStamped>& global_plan,
      const costmap_2d::Costmap2D& costmap,
      const std::string& global_frame,
      geometry_msgs::PoseStamped& global_pose,
      const nav_msgs::Odometry& base_odom,
      double rot_stopped_vel, double trans_stopped_vel,
      double xy_goal_tolerance, double yaw_goal_tolerance);

  /// Whether the robot is stopped: its velocities within the two limits.
  bool stopped(const nav_msgs::Odometry& base_odom,
      const double& rot_stopped_velocity,
      const double& trans_stopped_velocity);

};

#endif
