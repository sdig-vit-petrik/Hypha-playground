#include "move_base/recovery_behaviors.h"

#include <angles/angles.h>
#include <costmap_2d/cost_values.h>
#include <costmap_2d/costmap_layer.h>
#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <cmath>

#include "move_base/transform.h"

HYPHA_LOG_MODULE_INIT("move_base_recovery")

namespace move_base {

namespace {
namespace constraints = hypha::constraints;

double yawOf(const geometry_msgs::PoseStamped& pose)
{
  return Transform::fromMsg(pose.pose).yaw();
}
}  // namespace

// ---- clear_costmap_recovery

ClearCostmapRecovery::ClearCostmapRecovery(const std::string& name, double default_reset_distance,
                                           costmap_2d::Costmap2DRos* global_costmap,
                                           costmap_2d::Costmap2DRos* local_costmap)
  : global_costmap_(global_costmap), local_costmap_(local_costmap), name_(name)
{
  const hypha::ConfigView private_nh(name);
  reset_distance_ = private_nh.optional<double>("reset_distance", default_reset_distance, constraints::range(0.0, 1000.0));
  invert_area_to_clear_ = private_nh.optional<bool>("invert_area_to_clear", false);
  force_updating_ = private_nh.optional<bool>("force_updating", false);
  affected_maps_ = private_nh.optional<std::string>("affected_maps", std::string("both"));
  if (affected_maps_ != "local" && affected_maps_ != "global" && affected_maps_ != "both") {
    throw hypha::ConfigError("clear_costmap_recovery " + name + ": affected_maps '" + affected_maps_ +
                             "' is none of local, global and both");
  }

  const std::vector<std::string> clearable_layers =
    private_nh.optional<std::vector<std::string>>("layer_names").value_or(std::vector<std::string>{"obstacles"});
  for (const std::string& layer : clearable_layers) {
    HYPHA_LOG_INFO("Recovery behavior will clear layer '{}'", layer);
    clearable_layers_.insert(layer);
  }
}

void ClearCostmapRecovery::start(hypha::Time now)
{
  if (!invert_area_to_clear_) {
    HYPHA_LOG_WARN("Clearing {} costmap{} outside a square ({:.2f}m) large centered on the robot.", affected_maps_,
                   affected_maps_ == "both" ? "s" : "", reset_distance_);
  } else {
    HYPHA_LOG_WARN("Clearing {} costmap{} inside a square ({:.2f}m) large centered on the robot.", affected_maps_,
                   affected_maps_ == "both" ? "s" : "", reset_distance_);
  }

  if (affected_maps_ == "global" || affected_maps_ == "both") {
    clear(global_costmap_, now);
    if (force_updating_)
      global_costmap_->updateMap(now);
  }
  if (affected_maps_ == "local" || affected_maps_ == "both") {
    clear(local_costmap_, now);
    if (force_updating_)
      local_costmap_->updateMap(now);
  }
}

void ClearCostmapRecovery::clear(costmap_2d::Costmap2DRos* costmap, hypha::Time now)
{
  std::vector<std::shared_ptr<costmap_2d::Layer>>* plugins = costmap->getLayeredCostmap()->getPlugins();

  geometry_msgs::PoseStamped pose;
  if (!costmap->getRobotPose(pose, now)) {
    HYPHA_LOG_ERROR("Cannot clear map because pose cannot be retrieved");
    return;
  }

  const double x = pose.pose.position.x;
  const double y = pose.pose.position.y;

  for (const std::shared_ptr<costmap_2d::Layer>& plugin : *plugins) {
    std::string name = plugin->getName();
    const size_t slash = name.rfind('/');
    if (slash != std::string::npos) {
      name = name.substr(slash + 1);
    }

    if (clearable_layers_.count(name) != 0) {
      auto* layer = dynamic_cast<costmap_2d::CostmapLayer*>(plugin.get());
      if (layer == nullptr) {
        HYPHA_LOG_ERROR("Layer {} is not derived from costmap_2d::CostmapLayer", name);
        continue;
      }
      clearMap(layer, x, y);
    }
  }
}

void ClearCostmapRecovery::clearMap(costmap_2d::CostmapLayer* costmap, double pose_x, double pose_y)
{
  const double start_point_x = pose_x - reset_distance_ / 2;
  const double start_point_y = pose_y - reset_distance_ / 2;
  const double end_point_x = start_point_x + reset_distance_;
  const double end_point_y = start_point_y + reset_distance_;

  int start_x, start_y, end_x, end_y;
  costmap->worldToMapNoBounds(start_point_x, start_point_y, start_x, start_y);
  costmap->worldToMapNoBounds(end_point_x, end_point_y, end_x, end_y);

  costmap->clearArea(start_x, start_y, end_x, end_y, invert_area_to_clear_);

  // clearing is a change of cells that nothing marked: the costmap updates the whole layer
  const double ox = costmap->getOriginX(), oy = costmap->getOriginY();
  const double width = costmap->getSizeInMetersX(), height = costmap->getSizeInMetersY();
  costmap->addExtraBounds(ox, oy, ox + width, oy + height);
}

// ---- rotate_recovery

RotateRecovery::RotateRecovery(const std::string& name, const std::string& local_planner,
                               costmap_2d::Costmap2DRos* local_costmap)
  : local_costmap_(local_costmap)
{
  const hypha::ConfigView private_nh(name);
  const hypha::ConfigView blp_nh(local_planner);
  sim_granularity_ = private_nh.optional<double>("sim_granularity", 0.017, constraints::range(0.001, 1.0));

  acc_lim_th_ = blp_nh.optional<double>("acc_lim_theta", 3.2, constraints::range(0.0, 20.0));
  max_rotational_vel_ = blp_nh.optional<double>("max_vel_theta", 1.0, constraints::range(0.0, 20.0));
  min_rotational_vel_ = blp_nh.optional<double>("min_in_place_vel_theta", 0.4, constraints::range(0.0, 20.0));
  tolerance_ = blp_nh.optional<double>("yaw_goal_tolerance", 0.10, constraints::range(0.0, 7.0));

  world_model_ = std::make_unique<base_local_planner::CostmapModel>(*local_costmap_->getCostmap());
}

void RotateRecovery::start(hypha::Time now)
{
  HYPHA_LOG_WARN("Rotate recovery behavior started.");
  geometry_msgs::PoseStamped global_pose;
  local_costmap_->getRobotPose(global_pose, now);
  start_angle_ = yawOf(global_pose);
  got_180_ = false;
}

bool RotateRecovery::step(hypha::Time now, std::optional<geometry_msgs::Twist>& cmd_vel)
{
  geometry_msgs::PoseStamped global_pose;
  if (!local_costmap_->getRobotPose(global_pose, now)) {
    // no pose: upstream went on with the identity; there is nothing to rotate by
    HYPHA_LOG_ERROR_THROTTLE(1.0, "Rotate recovery has no pose of the robot");
    return true;
  }
  const double current_angle = yawOf(global_pose);

  if (got_180_ && std::fabs(angles::shortest_angular_distance(current_angle, start_angle_)) <= tolerance_) {
    return true;  // all the way around
  }

  double dist_left;
  if (!got_180_) {
    // If we haven't hit 180 yet, we need to rotate a half circle plus the distance to the 180 point
    const double distance_to_180 = std::fabs(angles::shortest_angular_distance(current_angle, start_angle_ + M_PI));
    dist_left = M_PI + distance_to_180;

    if (distance_to_180 < tolerance_) {
      got_180_ = true;
    }
  } else {
    // If we have hit the 180, we just have the distance back to the start
    dist_left = std::fabs(angles::shortest_angular_distance(current_angle, start_angle_));
  }

  const double x = global_pose.pose.position.x, y = global_pose.pose.position.y;

  // check if that velocity is legal by forward simulating
  double sim_angle = 0.0;
  while (sim_angle < dist_left) {
    const double theta = current_angle + sim_angle;

    // make sure that the point is legal, if it isn't... we'll abort
    const double footprint_cost = world_model_->footprintCost(x, y, theta, local_costmap_->getRobotFootprint(), 0.0, 0.0);
    if (footprint_cost < 0.0) {
      HYPHA_LOG_ERROR("Rotate recovery can't rotate in place because there is a potential collision. Cost: {:.2f}",
                      footprint_cost);
      return true;
    }

    sim_angle += sim_granularity_;
  }

  // compute the velocity that will let us stop by the time we reach the goal
  double vel = std::sqrt(2 * acc_lim_th_ * dist_left);

  // make sure that this velocity falls within the specified limits
  vel = std::min(std::max(vel, min_rotational_vel_), max_rotational_vel_);

  geometry_msgs::Twist cmd;
  cmd.linear.x = 0.0;
  cmd.linear.y = 0.0;
  cmd.angular.z = vel;
  cmd_vel = cmd;
  return false;
}

}  // namespace move_base
