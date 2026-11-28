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
#include <base_local_planner/goal_functions.h>

#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <stdexcept>

#include "move_base/transform.h"

HYPHA_LOG_MODULE_INIT("base_local_planner")

namespace base_local_planner {

  double getGoalPositionDistance(const geometry_msgs::PoseStamped& global_pose, double goal_x, double goal_y) {
    return hypot(goal_x - global_pose.pose.position.x, goal_y - global_pose.pose.position.y);
  }

  double getGoalOrientationAngleDifference(const geometry_msgs::PoseStamped& global_pose, double goal_th) {
    double yaw = move_base::Transform::fromMsg(global_pose.pose).yaw();
    return angles::shortest_angular_distance(yaw, goal_th);
  }

  void prunePlan(const geometry_msgs::PoseStamped& global_pose, std::vector<geometry_msgs::PoseStamped>& plan, std::vector<geometry_msgs::PoseStamped>& global_plan){
    if (global_plan.size() < plan.size())
      throw std::logic_error("prunePlan: the plan is longer than the global plan it is part of");
    std::vector<geometry_msgs::PoseStamped>::iterator it = plan.begin();
    std::vector<geometry_msgs::PoseStamped>::iterator global_it = global_plan.begin();
    while(it != plan.end()){
      const geometry_msgs::PoseStamped& w = *it;
      // Fixed error bound of 1 meter for now. Can reduce to a portion of the map size or based on the resolution
      double x_diff = global_pose.pose.position.x - w.pose.position.x;
      double y_diff = global_pose.pose.position.y - w.pose.position.y;
      double distance_sq = x_diff * x_diff + y_diff * y_diff;
      if(distance_sq < 1){
        HYPHA_LOG_DEBUG("Nearest waypoint to <{:f}, {:f}> is <{:f}, {:f}>", global_pose.pose.position.x, global_pose.pose.position.y, w.pose.position.x, w.pose.position.y);
        break;
      }
      it = plan.erase(it);
      global_it = global_plan.erase(global_it);
    }
  }

  bool transformGlobalPlan(
      const FrameLookup& global_from_frame,
      const std::vector<geometry_msgs::PoseStamped>& global_plan,
      const geometry_msgs::PoseStamped& global_pose,
      const costmap_2d::Costmap2D& costmap,
      const std::string& global_frame,
      std::vector<geometry_msgs::PoseStamped>& transformed_plan){
    transformed_plan.clear();

    if (global_plan.empty()) {
      HYPHA_LOG_ERROR("Received plan with zero length");
      return false;
    }

    const geometry_msgs::PoseStamped& plan_pose = global_plan[0];
    std::string plan_frame = plan_pose.header.frame_id;
    if (!plan_frame.empty() && plan_frame.front() == '/')
      plan_frame.erase(0, 1);

    // the transform of the plan's frame in the global frame, at the latest time TF has it (upstream's
    // lookup went through the time of the plan's stamp, and fixed frame = the plan's)
    move_base::Transform global_from_plan;
    if (plan_frame != global_frame) {
      const std::optional<move_base::Transform> found = global_from_frame(plan_frame);
      if (!found.has_value()) {
        HYPHA_LOG_ERROR("No Transform available Error: the frame {} of the plan in {}", plan_frame, global_frame);
        return false;
      }
      global_from_plan = *found;
    }

    // get the pose of the robot in the plan's frame
    const move_base::Transform robot_in_plan = global_from_plan.inverse() * move_base::Transform::fromMsg(global_pose.pose);
    const double robot_x = robot_in_plan.origin().x;
    const double robot_y = robot_in_plan.origin().y;

    //we'll keep points on the plan that are within the window that we're looking at
    double dist_threshold = std::max(costmap.getSizeInCellsX() * costmap.getResolution() / 2.0,
                                     costmap.getSizeInCellsY() * costmap.getResolution() / 2.0);

    unsigned int i = 0;
    double sq_dist_threshold = dist_threshold * dist_threshold;
    double sq_dist = 0;

    //we need to loop to a point on the plan that is within a certain distance of the robot
    while(i < (unsigned int)global_plan.size()) {
      double x_diff = robot_x - global_plan[i].pose.position.x;
      double y_diff = robot_y - global_plan[i].pose.position.y;
      sq_dist = x_diff * x_diff + y_diff * y_diff;
      if (sq_dist <= sq_dist_threshold) {
        break;
      }
      ++i;
    }

    //now we'll transform until points are outside of our distance threshold
    while(i < (unsigned int)global_plan.size() && sq_dist <= sq_dist_threshold) {
      const geometry_msgs::PoseStamped& pose = global_plan[i];
      geometry_msgs::PoseStamped newer_pose = pose;
      const geometry_msgs::Transform t = (global_from_plan * move_base::Transform::fromMsg(pose.pose)).toMsg();
      newer_pose.pose.position.x = t.translation.x;
      newer_pose.pose.position.y = t.translation.y;
      newer_pose.pose.position.z = t.translation.z;
      newer_pose.pose.orientation = t.rotation;
      newer_pose.header.frame_id = global_frame;
      transformed_plan.push_back(newer_pose);

      double x_diff = robot_x - pose.pose.position.x;
      double y_diff = robot_y - pose.pose.position.y;
      sq_dist = x_diff * x_diff + y_diff * y_diff;

      ++i;
    }

    return true;
  }

  bool getGoalPose(const FrameLookup& global_from_frame,
      const std::vector<geometry_msgs::PoseStamped>& global_plan,
      const std::string& global_frame, geometry_msgs::PoseStamped &goal_pose) {
    if (global_plan.empty())
    {
      HYPHA_LOG_ERROR("Received plan with zero length");
      return false;
    }

    const geometry_msgs::PoseStamped& plan_goal_pose = global_plan.back();
    std::string plan_frame = plan_goal_pose.header.frame_id;
    if (!plan_frame.empty() && plan_frame.front() == '/')
      plan_frame.erase(0, 1);

    move_base::Transform global_from_plan;
    if (plan_frame != global_frame) {
      const std::optional<move_base::Transform> found = global_from_frame(plan_frame);
      if (!found.has_value()) {
        HYPHA_LOG_ERROR("No Transform available Error: the frame {} of the plan in {}", plan_frame, global_frame);
        return false;
      }
      global_from_plan = *found;
    }

    goal_pose = plan_goal_pose;
    const geometry_msgs::Transform t = (global_from_plan * move_base::Transform::fromMsg(plan_goal_pose.pose)).toMsg();
    goal_pose.pose.position.x = t.translation.x;
    goal_pose.pose.position.y = t.translation.y;
    goal_pose.pose.position.z = t.translation.z;
    goal_pose.pose.orientation = t.rotation;
    goal_pose.header.frame_id = global_frame;
    return true;
  }

  bool isGoalReached(const FrameLookup& global_from_frame,
      const std::vector<geometry_msgs::PoseStamped>& global_plan,
      const costmap_2d::Costmap2D& costmap,
      const std::string& global_frame,
      geometry_msgs::PoseStamped& global_pose,
      const nav_msgs::Odometry& base_odom,
      double rot_stopped_vel, double trans_stopped_vel,
      double xy_goal_tolerance, double yaw_goal_tolerance){
    (void)costmap;

    //we assume the global goal is the last point in the global plan
    geometry_msgs::PoseStamped goal_pose;
    getGoalPose(global_from_frame, global_plan, global_frame, goal_pose);

    double goal_x = goal_pose.pose.position.x;
    double goal_y = goal_pose.pose.position.y;
    double goal_th = move_base::Transform::fromMsg(goal_pose.pose).yaw();

    //check to see if we've reached the goal position
    if(getGoalPositionDistance(global_pose, goal_x, goal_y) <= xy_goal_tolerance) {

      //check to see if the goal orientation has been reached
      if(fabs(getGoalOrientationAngleDifference(global_pose, goal_th)) <= yaw_goal_tolerance) {

        //make sure that we're actually stopped before returning success
        if(stopped(base_odom, rot_stopped_vel, trans_stopped_vel))
          return true;
      }
    }

    return false;
  }

  bool stopped(const nav_msgs::Odometry& base_odom,
      const double& rot_stopped_velocity, const double& trans_stopped_velocity){
    return fabs(base_odom.twist.twist.angular.z) <= rot_stopped_velocity
      && fabs(base_odom.twist.twist.linear.x) <= trans_stopped_velocity
      && fabs(base_odom.twist.twist.linear.y) <= trans_stopped_velocity;
  }
};
