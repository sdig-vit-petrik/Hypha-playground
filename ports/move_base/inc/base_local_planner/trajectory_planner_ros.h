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

#ifndef TRAJECTORY_ROLLOUT_TRAJECTORY_PLANNER_ROS_H_
#define TRAJECTORY_ROLLOUT_TRAJECTORY_PLANNER_ROS_H_

#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <hypha/hypha.h>

#include <base_local_planner/costmap_model.h>
#include <base_local_planner/map_grid_visualizer.h>
#include <base_local_planner/trajectory_planner.h>
#include <costmap_2d/costmap_2d_ros.h>

namespace base_local_planner {
  /**
   * @class TrajectoryPlannerROS
   * @brief A ROS wrapper for the trajectory controller that queries the param server to construct a controller
   *
   * Upstream is a nav_core::BaseLocalPlanner plugin: it subscribes to odometry, publishes the global
   * and the local plan and is reconfigured by dynamic_reconfigure. Here the owner gives it the
   * odometry and the time in the call, publishes the plans it exposes, and the parameters are those
   * of the table named in the constructor, with the defaults of upstream's BaseLocalPlanner.cfg (the
   * ones that held when dynamic_reconfigure started, not the ones of the wrapper's own param() calls).
   */
  class TrajectoryPlannerROS {
    public:
      /**
       * @brief  Constructs the planner
       * @param name The name of the table of its parameters
       * @param costmap_ros The costmap it plans in
       * @param controller_frequency The rate it is called at, in Hz: upstream took it from the
       *        controller_frequency of move_base (a parameter search upward); a rate of 0 or less
       *        gives upstream's 20 Hz
       * @throws hypha::ConfigError for a value out of range or a world model other than the costmap
       */
      TrajectoryPlannerROS(const std::string& name, costmap_2d::Costmap2DRos* costmap_ros, double controller_frequency);

      ~TrajectoryPlannerROS() = default;

      TrajectoryPlannerROS(const TrajectoryPlannerROS&) = delete;
      TrajectoryPlannerROS& operator=(const TrajectoryPlannerROS&) = delete;

      /**
       * @brief  Given the current position, orientation, and velocity of the robot, compute velocity commands to send to the base
       * @param base_odom The odometry of the robot: its twist is the velocity of the robot
       * @param now The time of the step, for the stamps of the plans
       * @param cmd_vel Will be filled with the velocity command to be passed to the robot base
       * @return True if a valid trajectory was found, false otherwise
       */
      bool computeVelocityCommands(const nav_msgs::Odometry& base_odom, hypha::Time now, geometry_msgs::Twist& cmd_vel);

      /**
       * @brief  Set the plan that the controller is following
       * @param orig_global_plan The plan to pass to the controller, in any frame the costmap's lookup
       *        can take to its global frame
       * @return True if the plan was updated successfully, false otherwise
       */
      bool setPlan(const std::vector<geometry_msgs::PoseStamped>& orig_global_plan);

      /**
       * @brief  Check if the goal pose has been achieved
       * @return True if achieved, false otherwise
       */
      bool isGoalReached() const
      {
        return reached_goal_;
      }

      /**
       * @brief Check if a trajectory of the given velocities is legal from the pose of the robot
       * @param vx_samp The x velocity of the trajectory; vy_samp, vtheta_samp the others
       * @param update_map Whether to give the planner the pose of the robot as its plan first
       *        (upstream's way to make the planner's map ready for the check)
       * @param base_odom The odometry of the robot
       * @return True if the trajectory is legal
       */
      bool checkTrajectory(double vx_samp, double vy_samp, double vtheta_samp, bool update_map,
                           const nav_msgs::Odometry& base_odom, hypha::Time now);

      /// As checkTrajectory(), the score of the trajectory: -1 for a trajectory that is not legal.
      double scoreTrajectory(double vx_samp, double vy_samp, double vtheta_samp, bool update_map,
                             const nav_msgs::Odometry& base_odom, hypha::Time now);

      /// The costs of the cells of the costmap as the planner scores them (upstream's `cost_cloud`).
      sensor_msgs::PointCloud2 costCloud(hypha::Time now)
      {
        return map_viz_.costCloud(costmap_, now);
      }

      /// The part of the plan near the robot that the last computeVelocityCommands followed.
      const std::vector<geometry_msgs::PoseStamped>& transformedPlan() const
      {
        return transformed_plan_;
      }

      /// The best trajectory of the last computeVelocityCommands, empty when none was valid.
      const std::vector<geometry_msgs::PoseStamped>& localPlan() const
      {
        return local_plan_;
      }

    private:
      /**
       * @brief  Once a goal position is reached... rotate to the goal orientation
       */
      bool rotateToGoal(const geometry_msgs::PoseStamped& global_pose, const geometry_msgs::PoseStamped& robot_vel, double goal_th, geometry_msgs::Twist& cmd_vel);

      /**
       * @brief  Once a goal position is reached... stop the robot with the acceleration limits
       */
      bool stopWithAccLimits(const geometry_msgs::PoseStamped& global_pose, const geometry_msgs::PoseStamped& robot_vel, geometry_msgs::Twist& cmd_vel);

      static double sign(double x){
        return x < 0.0 ? -1.0 : 1.0;
      }

      costmap_2d::Costmap2DRos* costmap_ros_;
      costmap_2d::Costmap2D* costmap_;
      std::unique_ptr<CostmapModel> world_model_;
      std::unique_ptr<TrajectoryPlanner> tc_;
      MapGridVisualizer map_viz_;

      double rot_stopped_velocity_, trans_stopped_velocity_;
      double xy_goal_tolerance_, yaw_goal_tolerance_, min_in_place_vel_th_;
      std::string global_frame_;
      std::string robot_base_frame_;
      double max_vel_th_, min_vel_th_;
      double acc_lim_x_, acc_lim_y_, acc_lim_theta_;
      double sim_period_;

      std::vector<geometry_msgs::PoseStamped> global_plan_;
      std::vector<geometry_msgs::PoseStamped> transformed_plan_;
      std::vector<geometry_msgs::PoseStamped> local_plan_;
      bool prune_plan_;
      bool rotating_to_goal_, reached_goal_, latch_xy_goal_tolerance_, xy_tolerance_latch_{false};
  };
};

#endif
