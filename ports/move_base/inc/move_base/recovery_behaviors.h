#pragma once

/// @file
/// The two recovery behaviors of upstream's default list, as steps. Upstream's are nav_core plugins
/// with a blocking runBehavior(); move_base here is a cycle that must return, so a behavior is
/// started and then stepped until it is done, and the rotation publishes one command per step.
///
///   clear_costmap_recovery::ClearCostmapRecovery  ->  ClearCostmapRecovery (done in its start)
///   rotate_recovery::RotateRecovery               ->  RotateRecovery (a rotation of 360 degrees)

#include <geometry_msgs/Twist.h>
#include <hypha/hypha.h>

#include <memory>
#include <optional>
#include <set>
#include <string>

#include <base_local_planner/costmap_model.h>
#include <costmap_2d/costmap_2d_ros.h>

namespace move_base {

class RecoveryBehavior
{
public:
  virtual ~RecoveryBehavior() = default;

  /// Begin the behavior. A behavior that is one action does it here and is done.
  virtual void start(hypha::Time now) = 0;

  /// One step of a behavior that has begun: true when it is done. @p cmd_vel is set when the
  /// behavior commands the base.
  virtual bool step(hypha::Time now, std::optional<geometry_msgs::Twist>& cmd_vel) = 0;
};

/// Clears the obstacle layers of the costmaps outside (or inside) a square around the robot.
class ClearCostmapRecovery final : public RecoveryBehavior
{
public:
  /// @param name the table of the behavior: reset_distance, invert_area_to_clear, force_updating,
  ///        affected_maps ("local", "global" or "both") and layer_names (the layers to clear, by
  ///        the name of their plugin)
  /// @param default_reset_distance the reset_distance of a table that has none
  ClearCostmapRecovery(const std::string& name, double default_reset_distance,
                       costmap_2d::Costmap2DRos* global_costmap, costmap_2d::Costmap2DRos* local_costmap);

  void start(hypha::Time now) override;
  bool step(hypha::Time, std::optional<geometry_msgs::Twist>&) override
  {
    return true;
  }

private:
  void clear(costmap_2d::Costmap2DRos* costmap, hypha::Time now);
  void clearMap(costmap_2d::CostmapLayer* costmap, double pose_x, double pose_y);

  costmap_2d::Costmap2DRos* global_costmap_;
  costmap_2d::Costmap2DRos* local_costmap_;
  std::string name_;
  double reset_distance_;
  bool invert_area_to_clear_;
  bool force_updating_;
  std::string affected_maps_;
  std::set<std::string> clearable_layers_;
};

/// Rotates the robot once around, as long as the footprint is free at every angle of the way.
class RotateRecovery final : public RecoveryBehavior
{
public:
  /// @param name the table of the behavior: sim_granularity
  /// @param local_planner the table of the local planner, whose acc_lim_theta, max_vel_theta,
  ///        min_in_place_vel_theta and yaw_goal_tolerance the rotation takes
  RotateRecovery(const std::string& name, const std::string& local_planner, costmap_2d::Costmap2DRos* local_costmap);

  void start(hypha::Time now) override;
  bool step(hypha::Time now, std::optional<geometry_msgs::Twist>& cmd_vel) override;

private:
  costmap_2d::Costmap2DRos* local_costmap_;
  std::unique_ptr<base_local_planner::CostmapModel> world_model_;
  double sim_granularity_, acc_lim_th_, max_rotational_vel_, min_rotational_vel_, tolerance_;
  double start_angle_{0.0};
  bool got_180_{false};
};

}  // namespace move_base
