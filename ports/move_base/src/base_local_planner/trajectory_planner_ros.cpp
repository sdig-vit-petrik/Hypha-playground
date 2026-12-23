/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, 2013, Willow Garage, Inc.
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

#include <base_local_planner/trajectory_planner_ros.h>

#include <algorithm>
#include <cmath>

#include <hypha/message_stamp.h>
#include <hypha_log/hypha_log.h>

#include <base_local_planner/goal_functions.h>
#include <move_base/transform.h>

HYPHA_LOG_MODULE_INIT("trajectory_planner_ros")

namespace base_local_planner {

  namespace {
    namespace constraints = hypha::constraints;

    double yawOf(const geometry_msgs::Pose& pose) {
      return move_base::Transform::fromMsg(pose).yaw();
    }
  }

  TrajectoryPlannerROS::TrajectoryPlannerROS(const std::string& name, costmap_2d::Costmap2DRos* costmap_ros, double controller_frequency) :
      costmap_ros_(costmap_ros), costmap_(costmap_ros->getCostmap()), rotating_to_goal_(false), reached_goal_(false) {
    const hypha::ConfigView private_nh(name);

    rot_stopped_velocity_ = 1e-2;
    trans_stopped_velocity_ = 1e-2;

    global_frame_ = costmap_ros_->getGlobalFrameID();
    robot_base_frame_ = costmap_ros_->getBaseFrameID();
    prune_plan_ = private_nh.optional<bool>("prune_plan", true);

    yaw_goal_tolerance_ = private_nh.optional<double>("yaw_goal_tolerance", 0.05, constraints::range(0.0, 7.0));
    xy_goal_tolerance_ = private_nh.optional<double>("xy_goal_tolerance", 0.10, constraints::range(0.0, 100.0));
    acc_lim_x_ = private_nh.optional<double>("acc_lim_x", 2.5, constraints::range(0.0, 20.0));
    acc_lim_y_ = private_nh.optional<double>("acc_lim_y", 2.5, constraints::range(0.0, 20.0));
    acc_lim_theta_ = private_nh.optional<double>("acc_lim_theta", 3.2, constraints::range(0.0, 20.0));
    const double stop_time_buffer = private_nh.optional<double>("stop_time_buffer", 0.2, constraints::range(0.0, 10.0));
    latch_xy_goal_tolerance_ = private_nh.optional<bool>("latch_xy_goal_tolerance", false);

    if (controller_frequency > 0) {
      sim_period_ = 1.0 / controller_frequency;
    } else {
      HYPHA_LOG_WARN("A controller_frequency less than 0 has been set. Ignoring the parameter, assuming a rate of 20Hz");
      sim_period_ = 0.05;
    }
    HYPHA_LOG_INFO("Sim period is set to {:.2f}", sim_period_);

    const double sim_time = private_nh.optional<double>("sim_time", 1.7, constraints::range(0.0, 10.0));
    const double sim_granularity = private_nh.optional<double>("sim_granularity", 0.025, constraints::range(0.001, 5.0));
    const double angular_sim_granularity = private_nh.optional<double>("angular_sim_granularity", 0.025, constraints::range(0.001, M_PI / 2));
    const int vx_samples = static_cast<int>(private_nh.optional<int64_t>("vx_samples", 20, constraints::range<int64_t>(1, 300)));
    const int vtheta_samples = static_cast<int>(private_nh.optional<int64_t>("vtheta_samples", 20, constraints::range<int64_t>(1, 300)));

    double path_distance_bias = private_nh.optional<double>("path_distance_bias", 0.6, constraints::range(0.0, 5.0));
    double goal_distance_bias = private_nh.optional<double>("goal_distance_bias", 0.8, constraints::range(0.0, 5.0));
    const double occdist_scale = private_nh.optional<double>("occdist_scale", 0.01, constraints::range(0.0, 5.0));

    // upstream's wrapper warned when it was not set and read it unset; the documented default is false
    const bool meter_scoring = private_nh.optional<bool>("meter_scoring", false);
    if (meter_scoring) {
      const double resolution = costmap_->getResolution();
      goal_distance_bias *= resolution;
      path_distance_bias *= resolution;
    }

    const double heading_lookahead = private_nh.optional<double>("heading_lookahead", 0.325, constraints::range(0.0, 5.0));
    const double oscillation_reset_dist = private_nh.optional<double>("oscillation_reset_dist", 0.05, constraints::range(0.0, 5.0));
    const double escape_reset_dist = private_nh.optional<double>("escape_reset_dist", 0.10, constraints::range(0.0, 5.0));
    const double escape_reset_theta = private_nh.optional<double>("escape_reset_theta", M_PI_2, constraints::range(0.0, 5.0));
    const bool holonomic_robot = private_nh.optional<bool>("holonomic_robot", true);
    const double max_vel_x = private_nh.optional<double>("max_vel_x", 0.55, constraints::range(0.0, 20.0));
    const double min_vel_x = private_nh.optional<double>("min_vel_x", 0.0, constraints::range(0.0, 20.0));

    max_vel_th_ = private_nh.optional<double>("max_vel_theta", 1.0, constraints::range(0.0, 20.0));
    min_vel_th_ = private_nh.optional<double>("min_vel_theta", -1.0, constraints::range(-20.0, 0.0));
    min_in_place_vel_th_ = private_nh.optional<double>("min_in_place_vel_theta", 0.4, constraints::range(0.0, 20.0));

    const double backup_vel = private_nh.optional<double>("escape_vel", -0.1, constraints::range(-2.0, 2.0));
    if (backup_vel >= 0.0)
      HYPHA_LOG_WARN("You've specified a positive escape velocity. This is probably not what you want and will cause the robot to move forward instead of backward. You should probably change your escape_vel parameter to be negative");

    const std::string world_model_type = private_nh.optional<std::string>("world_model", std::string("costmap"));
    if (world_model_type != "costmap")
      throw hypha::ConfigError("trajectory planner: the world model '" + world_model_type + "' is not supported: only costmap");
    const bool dwa = private_nh.optional<bool>("dwa", true);
    const bool heading_scoring = private_nh.optional<bool>("heading_scoring", false);
    const double heading_scoring_timestep = private_nh.optional<double>("heading_scoring_timestep", 0.8, constraints::range(0.0, 10.0));
    const bool simple_attractor = private_nh.optional<bool>("simple_attractor", false);

    // upstream's cfg default is the string "-0.3,-0.1,0.1,-0.3" (the last is a typo of its loader's list)
    const std::vector<double> y_vels = private_nh.optional<std::vector<double>>("y_vels").value_or(std::vector<double>{-0.3, -0.1, 0.1, 0.3});

    world_model_ = std::make_unique<CostmapModel>(*costmap_);
    tc_ = std::make_unique<TrajectoryPlanner>(*world_model_, *costmap_, costmap_ros_->getRobotFootprint(),
        acc_lim_x_, acc_lim_y_, acc_lim_theta_, sim_time, sim_granularity, vx_samples, vtheta_samples, path_distance_bias,
        goal_distance_bias, occdist_scale, heading_lookahead, oscillation_reset_dist, escape_reset_dist, escape_reset_theta, holonomic_robot,
        max_vel_x, min_vel_x, max_vel_th_, min_vel_th_, min_in_place_vel_th_, backup_vel,
        dwa, heading_scoring, heading_scoring_timestep, meter_scoring, simple_attractor, y_vels, stop_time_buffer, sim_period_, angular_sim_granularity);

    map_viz_.initialize(global_frame_,
                        [this](int cx, int cy, float &path_cost, float &goal_cost, float &occ_cost, float &total_cost){
                          return tc_->getCellCosts(cx, cy, path_cost, goal_cost, occ_cost, total_cost);
                        });
  }

  bool TrajectoryPlannerROS::stopWithAccLimits(const geometry_msgs::PoseStamped& global_pose, const geometry_msgs::PoseStamped& robot_vel, geometry_msgs::Twist& cmd_vel){
    //slow down with the maximum possible acceleration... we should really use the frequency that we're running at to determine what is feasible
    //but we'll use a tenth of a second to be consistent with the implementation of the local planner.
    double vx = sign(robot_vel.pose.position.x) * std::max(0.0, (fabs(robot_vel.pose.position.x) - acc_lim_x_ * sim_period_));
    double vy = sign(robot_vel.pose.position.y) * std::max(0.0, (fabs(robot_vel.pose.position.y) - acc_lim_y_ * sim_period_));

    double vel_yaw = yawOf(robot_vel.pose);
    double vth = sign(vel_yaw) * std::max(0.0, (fabs(vel_yaw) - acc_lim_theta_ * sim_period_));

    //we do want to check whether or not the command is valid
    double yaw = yawOf(global_pose.pose);
    bool valid_cmd = tc_->checkTrajectory(global_pose.pose.position.x, global_pose.pose.position.y, yaw,
        robot_vel.pose.position.x, robot_vel.pose.position.y, vel_yaw, vx, vy, vth);

    //if we have a valid command, we'll pass it on, otherwise we'll command all zeros
    if(valid_cmd){
      HYPHA_LOG_DEBUG("Slowing down... using vx, vy, vth: {:.2f}, {:.2f}, {:.2f}", vx, vy, vth);
      cmd_vel.linear.x = vx;
      cmd_vel.linear.y = vy;
      cmd_vel.angular.z = vth;
      return true;
    }

    cmd_vel.linear.x = 0.0;
    cmd_vel.linear.y = 0.0;
    cmd_vel.angular.z = 0.0;
    return false;
  }

  bool TrajectoryPlannerROS::rotateToGoal(const geometry_msgs::PoseStamped& global_pose, const geometry_msgs::PoseStamped& robot_vel, double goal_th, geometry_msgs::Twist& cmd_vel){
    double yaw = yawOf(global_pose.pose);
    double vel_yaw = yawOf(robot_vel.pose);
    cmd_vel.linear.x = 0;
    cmd_vel.linear.y = 0;
    double ang_diff = angles::shortest_angular_distance(yaw, goal_th);

    double v_theta_samp = ang_diff > 0.0 ? std::min(max_vel_th_,
        std::max(min_in_place_vel_th_, ang_diff)) : std::max(min_vel_th_,
        std::min(-1.0 * min_in_place_vel_th_, ang_diff));

    //take the acceleration limits of the robot into account
    double max_acc_vel = fabs(vel_yaw) + acc_lim_theta_ * sim_period_;
    double min_acc_vel = fabs(vel_yaw) - acc_lim_theta_ * sim_period_;

    v_theta_samp = sign(v_theta_samp) * std::min(std::max(fabs(v_theta_samp), min_acc_vel), max_acc_vel);

    //we also want to make sure to send a velocity that allows us to stop when we reach the goal given our acceleration limits
    double max_speed_to_stop = sqrt(2 * acc_lim_theta_ * fabs(ang_diff));

    v_theta_samp = sign(v_theta_samp) * std::min(max_speed_to_stop, fabs(v_theta_samp));

    // Re-enforce min_in_place_vel_th_.  It is more important than the acceleration limits.
    v_theta_samp = v_theta_samp > 0.0
      ? std::min( max_vel_th_, std::max( min_in_place_vel_th_, v_theta_samp ))
      : std::max( min_vel_th_, std::min( -1.0 * min_in_place_vel_th_, v_theta_samp ));

    //we still want to lay down the footprint of the robot and check if the action is legal
    bool valid_cmd = tc_->checkTrajectory(global_pose.pose.position.x, global_pose.pose.position.y, yaw,
        robot_vel.pose.position.x, robot_vel.pose.position.y, vel_yaw, 0.0, 0.0, v_theta_samp);

    HYPHA_LOG_DEBUG("Moving to desired goal orientation, th cmd: {:.2f}, valid_cmd: {}", v_theta_samp, valid_cmd);

    if(valid_cmd){
      cmd_vel.angular.z = v_theta_samp;
      return true;
    }

    cmd_vel.angular.z = 0.0;
    return false;
  }

  bool TrajectoryPlannerROS::setPlan(const std::vector<geometry_msgs::PoseStamped>& orig_global_plan){
    //reset the global plan
    global_plan_.clear();
    global_plan_ = orig_global_plan;

    //when we get a new plan, we also want to clear any latch we may have on goal tolerances
    xy_tolerance_latch_ = false;
    //reset the at goal flag
    reached_goal_ = false;
    return true;
  }

  bool TrajectoryPlannerROS::computeVelocityCommands(const nav_msgs::Odometry& base_odom, hypha::Time now, geometry_msgs::Twist& cmd_vel){
    local_plan_.clear();
    transformed_plan_.clear();

    //get the global pose of the robot
    geometry_msgs::PoseStamped global_pose;
    if (!costmap_ros_->getRobotPose(global_pose, now)) {
      return false;
    }

    //get the plan that is near the robot, in the frame of the costmap
    const auto global_from_frame = [this](const std::string& frame) {
      return costmap_ros_->lookupTransform(global_frame_, frame, hypha::Time{});
    };
    if (!transformGlobalPlan(global_from_frame, global_plan_, global_pose, *costmap_, global_frame_, transformed_plan_)) {
      HYPHA_LOG_WARN("Could not transform the global plan to the frame of the controller");
      return false;
    }

    //now we'll prune the plan based on the position of the robot
    if(prune_plan_)
      prunePlan(global_pose, transformed_plan_, global_plan_);

    geometry_msgs::PoseStamped drive_cmds;
    drive_cmds.header.frame_id = robot_base_frame_;

    // the velocity of the robot: its twist in a pose (x, y, and the angle of the rotation)
    geometry_msgs::PoseStamped robot_vel;
    robot_vel.header.frame_id = base_odom.child_frame_id;
    robot_vel.pose.position.x = base_odom.twist.twist.linear.x;
    robot_vel.pose.position.y = base_odom.twist.twist.linear.y;
    robot_vel.pose.orientation = move_base::Transform::fromPlanar(0.0, 0.0, base_odom.twist.twist.angular.z).toMsg().rotation;

    //if the global plan passed in is empty... we won't do anything
    if(transformed_plan_.empty())
      return false;

    const geometry_msgs::PoseStamped& goal_point = transformed_plan_.back();
    //we assume the global goal is the last point in the global plan
    const double goal_x = goal_point.pose.position.x;
    const double goal_y = goal_point.pose.position.y;

    const double yaw = yawOf(goal_point.pose);

    double goal_th = yaw;

    //check to see if we've reached the goal position
    if (xy_tolerance_latch_ || (getGoalPositionDistance(global_pose, goal_x, goal_y) <= xy_goal_tolerance_)) {

      //if the user wants to latch goal tolerance, if we ever reach the goal location, we'll
      //just rotate in place
      if (latch_xy_goal_tolerance_) {
        xy_tolerance_latch_ = true;
      }

      //check to see if the goal orientation has been reached
      double angle = getGoalOrientationAngleDifference(global_pose, goal_th);
      //check to see if the goal orientation has been reached
      if (fabs(angle) <= yaw_goal_tolerance_) {
        //set the velocity command to zero
        cmd_vel.linear.x = 0.0;
        cmd_vel.linear.y = 0.0;
        cmd_vel.angular.z = 0.0;
        rotating_to_goal_ = false;
        xy_tolerance_latch_ = false;
        reached_goal_ = true;
      } else {
        //copy over the odometry information
        tc_->updatePlan(transformed_plan_);
        Trajectory path = tc_->findBestPath(global_pose, robot_vel, drive_cmds);

        if ( ! rotating_to_goal_ && !base_local_planner::stopped(base_odom, rot_stopped_velocity_, trans_stopped_velocity_)) {
          if ( ! stopWithAccLimits(global_pose, robot_vel, cmd_vel)) {
            return false;
          }
        }
        //if we're stopped... then we want to rotate to goal
        else{
          //set this so that we know its OK to be moving
          rotating_to_goal_ = true;
          if(!rotateToGoal(global_pose, robot_vel, goal_th, cmd_vel)) {
            return false;
          }
        }
      }

      return true;
    }

    tc_->updatePlan(transformed_plan_);

    //compute what trajectory to drive along
    Trajectory path = tc_->findBestPath(global_pose, robot_vel, drive_cmds);

    //pass along drive commands
    cmd_vel.linear.x = drive_cmds.pose.position.x;
    cmd_vel.linear.y = drive_cmds.pose.position.y;
    cmd_vel.angular.z = yawOf(drive_cmds.pose);

    //if we cannot move... tell someone
    if (path.cost_ < 0) {
      HYPHA_LOG_DEBUG("The rollout planner failed to find a valid plan. This means that the footprint of the robot was in collision for all simulated trajectories.");
      return false;
    }

    HYPHA_LOG_DEBUG("A valid velocity command of ({:.2f}, {:.2f}, {:.2f}) was found for this cycle.",
        cmd_vel.linear.x, cmd_vel.linear.y, cmd_vel.angular.z);

    // Fill out the local plan
    for (unsigned int i = 0; i < path.getPointsSize(); ++i) {
      double p_x, p_y, p_th;
      path.getPoint(i, p_x, p_y, p_th);

      geometry_msgs::PoseStamped pose;
      pose.header.frame_id = global_frame_;
      pose.header.stamp = hypha::toRosTime(now);
      pose.pose.position.x = p_x;
      pose.pose.position.y = p_y;
      pose.pose.position.z = 0.0;
      pose.pose.orientation = move_base::Transform::fromPlanar(0.0, 0.0, p_th).toMsg().rotation;
      local_plan_.push_back(pose);
    }

    return true;
  }

  bool TrajectoryPlannerROS::checkTrajectory(double vx_samp, double vy_samp, double vtheta_samp, bool update_map,
                                              const nav_msgs::Odometry& base_odom, hypha::Time now){
    geometry_msgs::PoseStamped global_pose;
    if(costmap_ros_->getRobotPose(global_pose, now)){
      if(update_map){
        //we need to give the planne some sort of plan, so we'll give it one that stays at our current position
        std::vector<geometry_msgs::PoseStamped> plan;
        plan.push_back(global_pose);
        tc_->updatePlan(plan, true);
      }

      return tc_->checkTrajectory(global_pose.pose.position.x, global_pose.pose.position.y, yawOf(global_pose.pose),
          base_odom.twist.twist.linear.x,
          base_odom.twist.twist.linear.y,
          base_odom.twist.twist.angular.z, vx_samp, vy_samp, vtheta_samp);

    }
    HYPHA_LOG_WARN("Failed to get the pose of the robot. No trajectories will pass as legal in this case.");
    return false;
  }

  double TrajectoryPlannerROS::scoreTrajectory(double vx_samp, double vy_samp, double vtheta_samp, bool update_map,
                                               const nav_msgs::Odometry& base_odom, hypha::Time now){
    geometry_msgs::PoseStamped global_pose;
    if(costmap_ros_->getRobotPose(global_pose, now)){
      if(update_map){
        //we need to give the planne some sort of plan, so we'll give it one that stays at our current position
        std::vector<geometry_msgs::PoseStamped> plan;
        plan.push_back(global_pose);
        tc_->updatePlan(plan, true);
      }

      return tc_->scoreTrajectory(global_pose.pose.position.x, global_pose.pose.position.y, yawOf(global_pose.pose),
          base_odom.twist.twist.linear.x,
          base_odom.twist.twist.linear.y,
          base_odom.twist.twist.angular.z, vx_samp, vy_samp, vtheta_samp);

    }
    HYPHA_LOG_WARN("Failed to get the pose of the robot. No trajectories will pass as legal in this case.");
    return -1.0;
  }

};
