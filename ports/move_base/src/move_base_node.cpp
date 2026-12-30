#include "move_base/move_base_node.h"

#include <hypha/companions/node_state.h>
#include <hypha/message_stamp.h>
#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <cmath>

HYPHA_LOG_MODULE_INIT("move_base")

namespace move_base {

namespace {
namespace constraints = hypha::constraints;

double distance(const geometry_msgs::PoseStamped& p1, const geometry_msgs::PoseStamped& p2)
{
  return hypot(p1.pose.position.x - p2.pose.position.x, p1.pose.position.y - p2.pose.position.y);
}

std::string stripSlash(const std::string& frame)
{
  return !frame.empty() && frame.front() == '/' ? frame.substr(1) : frame;
}

}  // namespace

uint64_t MoveBaseNode::gridBound(const std::string& costmap)
{
  const hypha::ConfigView table(costmap);
  for (const std::string& plugin : table.optional<std::vector<std::string>>("plugins").value_or(std::vector<std::string>{})) {
    const std::string type = hypha::ConfigView(table.name(plugin)).optional<std::string>("type", std::string());
    if (type == "static" || type == "costmap_2d::StaticLayer") {
      return kMaxStaticGridBytes;
    }
  }
  const double width = table.optional<double>("width", 10.0, constraints::range(0.1, 100000.0));
  const double height = table.optional<double>("height", 10.0, constraints::range(0.1, 100000.0));
  const double resolution = table.optional<double>("resolution", 0.05, constraints::range(0.001, 50.0));
  const double cells = std::ceil(width / resolution) * std::ceil(height / resolution);
  // the cells, a byte each, and the header of the grid, its frame and its pose
  return static_cast<uint64_t>(std::min(cells, static_cast<double>(kMaxStaticGridBytes))) + 1024;
}

MoveBaseNode::MoveBaseNode()
{
  const hypha::ConfigView private_nh = hypha::config();

  // upstream's `base_global_planner` and `base_local_planner` named plugins; the ports are these two
  const std::string global_planner = private_nh.optional<std::string>("base_global_planner", std::string("navfn/NavfnROS"));
  const std::string local_planner = private_nh.optional<std::string>("base_local_planner", std::string("base_local_planner/TrajectoryPlannerROS"));
  if (global_planner != "navfn/NavfnROS")
    throw hypha::ConfigError("move_base: base_global_planner '" + global_planner + "' is not ported: navfn/NavfnROS");
  if (local_planner != "base_local_planner/TrajectoryPlannerROS")
    throw hypha::ConfigError("move_base: base_local_planner '" + local_planner + "' is not ported: base_local_planner/TrajectoryPlannerROS");

  planner_frequency_ = private_nh.optional<double>("planner_frequency", 0.0, constraints::range(0.0, 100.0));
  controller_frequency_ = private_nh.optional<double>("controller_frequency", 20.0, constraints::range(0.1, 100.0));
  planner_patience_ = private_nh.optional<double>("planner_patience", 5.0, constraints::range(0.0, 100.0));
  controller_patience_ = private_nh.optional<double>("controller_patience", 15.0, constraints::range(0.0, 100.0));
  max_planning_retries_ = static_cast<int>(private_nh.optional<int64_t>("max_planning_retries", -1, constraints::range<int64_t>(-1, 1000)));  // disabled by default
  oscillation_timeout_ = private_nh.optional<double>("oscillation_timeout", 0.0, constraints::range(0.0, 60.0));
  oscillation_distance_ = private_nh.optional<double>("oscillation_distance", 0.5, constraints::range(0.0, 10.0));

  make_plan_clear_costmap_ = private_nh.optional<bool>("make_plan_clear_costmap", true);
  make_plan_add_unreachable_goal_ = private_nh.optional<bool>("make_plan_add_unreachable_goal", true);

  circumscribed_radius_ = private_nh.optional<double>("local_costmap_circumscribed_radius", 0.46, constraints::range(0.0, 100.0));
  clearing_radius_ = private_nh.optional<double>("clearing_radius", circumscribed_radius_, constraints::range(0.0, 100.0));
  conservative_reset_dist_ = private_nh.optional<double>("conservative_reset_dist", 3.0, constraints::range(0.0, 50.0));

  shutdown_costmaps_ = private_nh.optional<bool>("shutdown_costmaps", false);
  clearing_rotation_allowed_ = private_nh.optional<bool>("clearing_rotation_allowed", true);
  recovery_behavior_enabled_ = private_nh.optional<bool>("recovery_behavior_enabled", true);

  planner_costmap_ = std::make_unique<costmap_2d::Costmap2DRos>("global_costmap");
  controller_costmap_ = std::make_unique<costmap_2d::Costmap2DRos>("local_costmap");
  for (costmap_2d::Costmap2DRos* costmap : {planner_costmap_.get(), controller_costmap_.get()}) {
    costmap->setTransformLookup([this](const std::string& target, const std::string& source, hypha::Time stamp) {
      return lookupTimed(target, source, stamp);
    });
    if (costmap->staticLayer() != nullptr) {
      costmap->staticLayer()->setMapTransformLookup([this, costmap](const std::string& map_frame) {
        return lookupTransform(costmap->getGlobalFrameID(), map_frame, hypha::Time{});
      });
    }
  }
  // one input for each observation source of the obstacle layers, named as the source (upstream
  // subscribed to the `topic` of the source; here the topic is that of `[ports.inputs.<source>]`)
  std::map<std::string, std::string> source_types;
  for (costmap_2d::Costmap2DRos* costmap : {planner_costmap_.get(), controller_costmap_.get()}) {
    if (costmap->obstacleLayer() == nullptr) {
      continue;
    }
    for (const auto& [source, type] : costmap->obstacleLayer()->sourceTypes()) {
      const auto [position, inserted] = source_types.emplace(source, type);
      if (!inserted && position->second != type) {
        throw hypha::ConfigError("move_base: the observation source '" + source + "' is of the data type " + position->second +
                                 " in one costmap and " + type + " in the other");
      }
    }
  }
  for (const auto& [source, type] : source_types) {
    if (type == "LaserScan") {
      laser_ports_[source] = std::make_unique<LaserPort>(*this, source, hypha::optionalTopic, hypha::advisory, hypha::unsupervised);
    } else {
      cloud_ports_[source] = std::make_unique<CloudPort>(
          *this, source, hypha::optionalTopic, hypha::advisory, hypha::unsupervised, hypha::perStep(3));
    }
  }

  planner_ = std::make_unique<navfn::NavfnROS>("NavfnROS", planner_costmap_.get());
  tc_ = std::make_unique<base_local_planner::TrajectoryPlannerROS>("TrajectoryPlannerROS", controller_costmap_.get(), controller_frequency_);

  // upstream paused the costmaps and started them once the planners were there
  planner_costmap_->start();
  controller_costmap_->start();
  if (shutdown_costmaps_) {
    HYPHA_LOG_DEBUG("Stopping costmaps initially");
    planner_costmap_->stop();
    controller_costmap_->stop();
  }

  loadRecoveryBehaviors();

  this->setRate(hypha::Hz(controller_frequency_));
}

MoveBaseNode::~MoveBaseNode() = default;

// ---- recovery behaviors

void MoveBaseNode::loadRecoveryBehaviors()
{
  const hypha::ConfigView private_nh = hypha::config();
  const std::optional<std::vector<std::string>> names = private_nh.optional<std::vector<std::string>>("recovery_behaviors");
  if (!names.has_value()) {
    // the default list of upstream: clear the costmaps around the robot, rotate, clear them further, rotate
    auto& list = recovery_behaviors_;
    list.push_back(std::make_unique<ClearCostmapRecovery>("conservative_reset", conservative_reset_dist_,
                                                          planner_costmap_.get(), controller_costmap_.get()));
    recovery_behavior_names_.push_back("conservative_reset");
    if (clearing_rotation_allowed_) {
      list.push_back(std::make_unique<RotateRecovery>("rotate_recovery", "TrajectoryPlannerROS", controller_costmap_.get()));
      recovery_behavior_names_.push_back("rotate_recovery");
    }
    list.push_back(std::make_unique<ClearCostmapRecovery>("aggressive_reset", circumscribed_radius_ * 4,
                                                          planner_costmap_.get(), controller_costmap_.get()));
    recovery_behavior_names_.push_back("aggressive_reset");
    if (clearing_rotation_allowed_) {
      list.push_back(std::make_unique<RotateRecovery>("rotate_recovery", "TrajectoryPlannerROS", controller_costmap_.get()));
      recovery_behavior_names_.push_back("rotate_recovery");
    }
    return;
  }
  for (const std::string& name : *names) {
    const std::string type = hypha::ConfigView(name).required<std::string>("type", constraints::nonempty());
    if (type == "clear_costmap" || type == "clear_costmap_recovery/ClearCostmapRecovery") {
      recovery_behaviors_.push_back(std::make_unique<ClearCostmapRecovery>(name, 3.0, planner_costmap_.get(), controller_costmap_.get()));
    } else if (type == "rotate" || type == "rotate_recovery/RotateRecovery") {
      recovery_behaviors_.push_back(std::make_unique<RotateRecovery>(name, "TrajectoryPlannerROS", controller_costmap_.get()));
    } else {
      throw hypha::ConfigError("move_base: the recovery behavior '" + name + "' is of the type '" + type +
                               "'; the types are clear_costmap and rotate");
    }
    recovery_behavior_names_.push_back(name);
  }
}

// ---- TF

std::optional<costmap_2d::Costmap2DRos::TimedTransform> MoveBaseNode::lookupTimed(
  const std::string& target, const std::string& source, hypha::Time stamp) const
{
  const std::string t = stripSlash(target), s = stripSlash(source);
  if (t == s) {
    return costmap_2d::Costmap2DRos::TimedTransform(Transform());
  }
  const auto found = stamp.nanos() == 0 ? transforms.lookupLatest(t, s) : transforms.lookup(t, s, stamp);
  if (!found) {
    return std::nullopt;
  }
  // a static chain has the stamp 0 (Transforms::lookupLatest)
  return costmap_2d::Costmap2DRos::TimedTransform(
    Transform::fromMsg(found->transform), hypha::fromRosTime(found->header.stamp).value_or(hypha::Time{}));
}

std::optional<Transform> MoveBaseNode::lookupTransform(const std::string& target, const std::string& source,
                                                       hypha::Time stamp) const
{
  const auto found = lookupTimed(target, source, stamp);
  return found.has_value() ? std::optional<Transform>(found->transform) : std::nullopt;
}

// ---- the costmaps' input

void MoveBaseNode::feedCostmaps(const hypha::CycleTime& time)
{
  costmap_2d::Costmap2DRos* costmaps[2] = {planner_costmap_.get(), controller_costmap_.get()};

  // the footprint of a costmap, from its topic
  for (const geometry_msgs::Polygon& polygon : global_footprint.samples()) {
    planner_costmap_->setUnpaddedRobotFootprintPolygon(polygon);
  }
  for (const geometry_msgs::Polygon& polygon : local_footprint.samples()) {
    controller_costmap_->setUnpaddedRobotFootprintPolygon(polygon);
  }

  for (const nav_msgs::OccupancyGrid& grid : map.samples()) {
    for (costmap_2d::Costmap2DRos* costmap : costmaps) {
      if (costmap->staticLayer() != nullptr) {
        costmap->staticLayer()->setMap(grid);
      }
    }
  }

  const auto enqueue = [this](const std::string& source, auto&& data) {
    if (pending_.size() >= 100) {
      HYPHA_LOG_WARN_THROTTLE(5.0, "Observations wait for their transforms: the oldest is dropped");
      pending_.pop_front();
    }
    pending_.push_back({source, data, {false, false}});
  };
  for (auto& [source, port] : laser_ports_) {
    for (const sensor_msgs::LaserScan& laser_scan : port->samples()) {
      enqueue(source, laser_scan);
    }
  }
  for (auto& [source, port] : cloud_ports_) {
    for (const sensor_msgs::PointCloud2& cloud : port->samples()) {
      enqueue(source, cloud);
    }
  }
  // in order: an observation that waits holds the ones after it
  while (!pending_.empty()) {
    PendingScan& entry = pending_.front();
    bool waiting = false;
    for (size_t i = 0; i < 2; ++i) {
      costmap_2d::ObstacleLayer* layer = costmaps[i]->obstacleLayer();
      if (entry.done[i] || layer == nullptr || !layer->hasSource(entry.source)) {
        entry.done[i] = true;
        continue;
      }
      const std::string global_frame = costmaps[i]->getGlobalFrameID();
      const auto lookup = [&](const std::string& frame, hypha::Time stamp) {
        return lookupTransform(global_frame, frame, stamp);
      };
      const auto result = std::holds_alternative<sensor_msgs::LaserScan>(entry.data)
        ? layer->addLaserScan(entry.source, std::get<sensor_msgs::LaserScan>(entry.data), lookup)
        : layer->addPointCloud2(entry.source, std::get<sensor_msgs::PointCloud2>(entry.data), lookup);
      if (result == costmap_2d::ObstacleLayer::ScanResult::Done) {
        entry.done[i] = true;
      } else {
        waiting = true;
      }
    }
    if (waiting) {
      break;
    }
    pending_.pop_front();
  }
  (void)time;
}

void MoveBaseNode::updateCostmaps(const hypha::CycleTime& time)
{
  planner_costmap_->updateIfDue(time.now);
  controller_costmap_->updateIfDue(time.now);

  // the voxel layers' own outputs
  const auto voxel_outputs = {std::tuple{planner_costmap_.get(), &global_voxel_grid, &global_clearing_endpoints},
                              std::tuple{controller_costmap_.get(), &local_voxel_grid, &local_clearing_endpoints}};
  for (const auto& [costmap, grid, endpoints] : voxel_outputs) {
    costmap_2d::VoxelLayer* layer = costmap->voxelLayer();
    if (layer == nullptr) {
      continue;
    }
    layer->setPublishClearingEndpoints(endpoints->enabled());
    if (auto voxels = layer->takeVoxelGrid(); voxels && grid->enabled()) {
      grid->send(*voxels);
    }
    if (auto cloud = layer->takeClearingEndpoints()) {
      endpoints->send(*cloud);
    }
  }

  const auto outputs = {std::tuple{planner_costmap_.get(), &global_costmap, &global_costmap_updates, &global_published_footprint},
                        std::tuple{controller_costmap_.get(), &local_costmap, &local_costmap_updates, &local_published_footprint}};
  for (const auto& [costmap, grid, updates, footprint] : outputs) {
    if (auto published = costmap->takePublishedFootprint()) {
      footprint->send(*published);
    }
    if (auto publication = costmap->publishDue(time.now)) {
      if (publication->grid) {
        grid->send(*publication->grid);
      }
      if (publication->update) {
        updates->send(*publication->update);
      }
    }
  }
}

// ---- the goal

bool MoveBaseNode::isQuaternionValid(const geometry_msgs::Quaternion& q)
{
  // first we need to check if the quaternion has nan's or infs
  if (!std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w)) {
    HYPHA_LOG_ERROR("Quaternion has nans or infs... discarding as a navigation goal");
    return false;
  }

  const double length2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;

  // next, we need to check if the length of the quaternion is close to zero
  if (length2 < 1e-6) {
    HYPHA_LOG_ERROR("Quaternion has length close to zero... discarding as navigation goal");
    return false;
  }

  // next, we need to normalize the quaternion, and check that the z-axis stays vertical: the
  // z component of the rotated (0, 0, 1) is 1 - 2 (x^2 + y^2) of the unit quaternion
  const double dot = 1.0 - 2.0 * (q.x * q.x + q.y * q.y) / length2;

  if (std::fabs(dot - 1) > 1e-3) {
    HYPHA_LOG_ERROR("Quaternion is invalid... for navigation the z-axis of the quaternion must be close to vertical.");
    return false;
  }

  return true;
}

geometry_msgs::PoseStamped MoveBaseNode::goalToGlobalFrame(const geometry_msgs::PoseStamped& goal_pose_msg)
{
  const std::string global_frame = planner_costmap_->getGlobalFrameID();
  const std::string goal_frame = stripSlash(goal_pose_msg.header.frame_id);
  if (goal_frame == global_frame || goal_frame.empty()) {
    geometry_msgs::PoseStamped goal_pose = goal_pose_msg;
    goal_pose.header.frame_id = global_frame;
    return goal_pose;
  }

  const std::optional<Transform> global_from_goal_frame = lookupTransform(global_frame, goal_frame, hypha::Time{});
  if (!global_from_goal_frame.has_value()) {
    HYPHA_LOG_WARN("Failed to transform the goal pose from {} into the {} frame", goal_frame, global_frame);
    return goal_pose_msg;
  }

  const Transform global_from_goal = *global_from_goal_frame * Transform::fromMsg(goal_pose_msg.pose);
  geometry_msgs::PoseStamped global_pose = goal_pose_msg;
  const geometry_msgs::Transform t = global_from_goal.toMsg();
  global_pose.pose.position.x = t.translation.x;
  global_pose.pose.position.y = t.translation.y;
  global_pose.pose.position.z = t.translation.z;
  global_pose.pose.orientation = t.rotation;
  global_pose.header.frame_id = global_frame;
  return global_pose;
}

void MoveBaseNode::startGoal(const geometry_msgs::PoseStamped& new_goal, const hypha::CycleTime& time)
{
  if (active_) {
    // the action server preempted the goal that was active
    endGoal(move_base_msgs::MoveBaseStatus::PREEMPTED, "Preempted by a new goal");
  }

  if (!isQuaternionValid(new_goal.pose.orientation)) {
    goal_ = new_goal;
    emitStatus(move_base_msgs::MoveBaseStatus::ABORTED, "Aborting on goal because it was sent with an invalid quaternion");
    return;
  }

  goal_ = goalToGlobalFrame(new_goal);

  recovery_index_ = 0;
  state_ = MoveBaseState::PLANNING;
  recovering_ = false;
  active_ = true;

  publishZeroVelocity();
  run_planner_ = true;
  next_plan_at_ = time.now;
  current_goal.send(goal_);
  HYPHA_LOG_DEBUG("move_base has received a goal of x: {:.2f}, y: {:.2f}", goal_.pose.position.x, goal_.pose.position.y);

  // upstream started the costmaps that shutdown_costmaps had stopped
  if (shutdown_costmaps_) {
    HYPHA_LOG_DEBUG("Starting up costmaps that were shut down previously");
    planner_costmap_->start();
    controller_costmap_->start();
  }

  last_valid_control_ = time.now;
  last_valid_plan_ = time.now;
  last_oscillation_reset_ = time.now;
  planning_retries_ = 0;
  new_global_plan_ = false;
  oscillation_pose_ = geometry_msgs::PoseStamped();
}

void MoveBaseNode::endGoal(uint8_t state, const std::string& text)
{
  resetState();
  emitStatus(state, text);
  active_ = false;
}

void MoveBaseNode::cancelGoal(const std::string& text)
{
  if (!active_) {
    return;
  }
  HYPHA_LOG_DEBUG("Move base preempting the current goal");
  endGoal(move_base_msgs::MoveBaseStatus::PREEMPTED, text);
}

void MoveBaseNode::resetState()
{
  // Disable the planner thread
  run_planner_ = false;

  // Reset statemachine
  state_ = MoveBaseState::PLANNING;
  recovery_index_ = 0;
  recovering_ = false;
  recovery_trigger_ = RecoveryTrigger::PLANNING_R;
  publishZeroVelocity();

  // if we shutdown our costmaps when we're deactivated... we'll do that now
  if (shutdown_costmaps_) {
    HYPHA_LOG_DEBUG("Stopping costmaps");
    planner_costmap_->stop();
    controller_costmap_->stop();
  }
}

void MoveBaseNode::publishZeroVelocity()
{
  cmd_out_ = geometry_msgs::Twist();
}

void MoveBaseNode::emitStatus(uint8_t state, const std::string& text)
{
  move_base_msgs::MoveBaseStatus message;
  message.state = state;
  message.phase = static_cast<uint8_t>(state_);
  message.text = text;
  message.goal = goal_;
  message.base_position = base_position_;
  status_out_.push_back(std::move(message));
}

// ---- planning

bool MoveBaseNode::makePlan(const geometry_msgs::PoseStamped& goal, std::vector<geometry_msgs::PoseStamped>& plan)
{
  plan.clear();

  // get the starting pose of the robot
  geometry_msgs::PoseStamped global_pose;
  if (!planner_costmap_->getRobotPose(global_pose, now_)) {
    HYPHA_LOG_WARN("Unable to get starting pose of robot, unable to create global plan");
    return false;
  }

  const geometry_msgs::PoseStamped& start = global_pose;

  // if the planner fails or returns a zero length plan, planning failed
  planner_->setTime(now_);
  if (!planner_->makePlan(start, goal, plan) || plan.empty()) {
    HYPHA_LOG_DEBUG("Failed to find a  plan to point ({:.2f}, {:.2f})", goal.pose.position.x, goal.pose.position.y);
    return false;
  }

  return true;
}

void MoveBaseNode::planStep(const hypha::CycleTime& time)
{
  if (!active_ || !run_planner_) {
    return;
  }
  if (planner_frequency_ > 0 && time.now < next_plan_at_) {
    return;
  }
  const hypha::Time start_time = time.now;

  std::vector<geometry_msgs::PoseStamped> plan;
  const bool got_plan = makePlan(goal_, plan);

  if (got_plan) {
    HYPHA_LOG_DEBUG("Got Plan with {} points!", plan.size());
    latest_plan_ = std::move(plan);
    last_valid_plan_ = time.now;
    planning_retries_ = 0;
    new_global_plan_ = true;

    if (planner_->visualizePotential() && potential.enabled()) {
      potential.send(planner_->potentialCloud());
    }

    nav_msgs::Path path;
    path.header.frame_id = planner_costmap_->getGlobalFrameID();
    path.header.stamp = time.stamp;
    path.poses = latest_plan_;
    this->plan.send(path);

    // pointer swap of upstream: the controller takes the plan in its next step
    if (run_planner_) {
      state_ = MoveBaseState::CONTROLLING;
    }
    if (planner_frequency_ <= 0) {
      run_planner_ = false;
    }
  } else if (state_ == MoveBaseState::PLANNING) {
    HYPHA_LOG_DEBUG("No Plan...");
    const hypha::Time attempt_end = last_valid_plan_ + hypha::Duration::fromSeconds(planner_patience_);

    // check if we've tried to make a plan for over our time limit or our maximum number of retries
    // issue #496: we stop planning when one of the conditions is true, but if max_planning_retries_
    // is negative (the default), it is just ignored and we have the same behavior as ever
    ++planning_retries_;
    if (run_planner_ && (time.now > attempt_end || (max_planning_retries_ >= 0 && planning_retries_ > static_cast<uint32_t>(max_planning_retries_)))) {
      // we'll move into our obstacle clearing mode
      state_ = MoveBaseState::CLEARING;
      run_planner_ = false;  // proper solution for issue #523
      publishZeroVelocity();
      recovery_trigger_ = RecoveryTrigger::PLANNING_R;
    }
  }

  // take a break between planning
  if (planner_frequency_ > 0) {
    next_plan_at_ = start_time + hypha::Duration::fromSeconds(1.0 / planner_frequency_);
  }
}

// ---- the control cycle

bool MoveBaseNode::executeCycle(const hypha::CycleTime& time)
{
  geometry_msgs::Twist cmd;

  // update feedback to correspond to our curent position
  geometry_msgs::PoseStamped global_pose;
  planner_costmap_->getRobotPose(global_pose, time.now);
  const geometry_msgs::PoseStamped& current_position = global_pose;
  base_position_ = current_position;

  // check to see if we've moved far enough to reset our oscillation timeout
  if (distance(current_position, oscillation_pose_) >= oscillation_distance_) {
    last_oscillation_reset_ = time.now;
    oscillation_pose_ = current_position;

    // if our last recovery was caused by oscillation, we want to reset the recovery index
    if (recovery_trigger_ == RecoveryTrigger::OSCILLATION_R)
      recovery_index_ = 0;
  }

  // check that the observation buffers for the costmap are current, we don't want to drive blind
  if (!controller_costmap_->isCurrent()) {
    HYPHA_LOG_WARN("[move_base]:Sensor data is out of date, we're not going to allow commanding of the base for safety");
    publishZeroVelocity();
    return false;
  }

  if (new_global_plan_) {
    // make sure to set the new plan flag to false
    new_global_plan_ = false;

    HYPHA_LOG_DEBUG("Got a new plan");

    // do a pointer swap under mutex
    if (!tc_->setPlan(latest_plan_)) {
      // ABORT and SHUTDOWN COSTMAPS
      HYPHA_LOG_ERROR("Failed to pass global plan to the controller, aborting.");
      endGoal(move_base_msgs::MoveBaseStatus::ABORTED, "Failed to pass global plan to the controller.");
      return true;
    }

    // make sure to reset recovery_index_ since we were able to find a valid plan
    if (recovery_trigger_ == RecoveryTrigger::PLANNING_R)
      recovery_index_ = 0;
  }

  // the move_base state machine, handled as a switch statement
  switch (state_) {
    // if we are in a planning state, then we'll attempt to make a plan
    case MoveBaseState::PLANNING:
      run_planner_ = true;
      HYPHA_LOG_DEBUG("Waiting for plan, in the planning state.");
      break;

    // if we're controlling, we'll attempt to find valid velocity commands
    case MoveBaseState::CONTROLLING: {
      HYPHA_LOG_DEBUG("In controlling state.");

      // check to see if we've reached our goal
      if (tc_->isGoalReached()) {
        HYPHA_LOG_DEBUG("Goal reached!");
        endGoal(move_base_msgs::MoveBaseStatus::SUCCEEDED, "Goal reached.");
        return true;
      }

      // check for an oscillation condition
      if (oscillation_timeout_ > 0.0 &&
          last_oscillation_reset_ + hypha::Duration::fromSeconds(oscillation_timeout_) < time.now) {
        publishZeroVelocity();
        state_ = MoveBaseState::CLEARING;
        recovery_trigger_ = RecoveryTrigger::OSCILLATION_R;
      }

      const bool commanded = tc_->computeVelocityCommands(base_odom_, time.now, cmd);
      if (cost_cloud.enabled()) {
        cost_cloud.send(tc_->costCloud(time.now));
      }
      if (commanded) {
        HYPHA_LOG_DEBUG("Got a valid command from the local planner: {:.3f}, {:.3f}, {:.3f}", cmd.linear.x, cmd.linear.y, cmd.angular.z);
        last_valid_control_ = time.now;
        // make sure that we send the velocity command to the base
        cmd_out_ = cmd;
        if (recovery_trigger_ == RecoveryTrigger::CONTROLLING_R)
          recovery_index_ = 0;

        nav_msgs::Path global, local;
        global.header.frame_id = local.header.frame_id = planner_costmap_->getGlobalFrameID();
        global.header.stamp = local.header.stamp = time.stamp;
        global.poses = tc_->transformedPlan();
        local.poses = tc_->localPlan();
        global_plan.send(global);
        local_plan.send(local);
      } else {
        HYPHA_LOG_DEBUG("The local planner could not find a valid plan.");
        const hypha::Time attempt_end = last_valid_control_ + hypha::Duration::fromSeconds(controller_patience_);

        // check if we've tried to find a valid control for longer than our time limit
        if (time.now > attempt_end) {
          // we'll move into our obstacle clearing mode
          publishZeroVelocity();
          state_ = MoveBaseState::CLEARING;
          recovery_trigger_ = RecoveryTrigger::CONTROLLING_R;
        } else {
          // otherwise, if we can't find a valid control, we'll go back to planning
          last_valid_plan_ = time.now;
          planning_retries_ = 0;
          state_ = MoveBaseState::PLANNING;
          publishZeroVelocity();

          // enable the planner thread in case it isn't running on a clock
          run_planner_ = true;
        }
      }
      break;
    }

    // we'll try to clear out space with any user-provided recovery behaviors
    case MoveBaseState::CLEARING:
      HYPHA_LOG_DEBUG("In clearing/recovery state");
      // we'll invoke whatever recovery behavior we're currently on if they're enabled
      if (recovery_behavior_enabled_ && recovery_index_ < recovery_behaviors_.size()) {
        HYPHA_LOG_DEBUG("Executing behavior {} of {}", recovery_index_ + 1, recovery_behaviors_.size());

        if (!recovering_) {
          move_base_msgs::RecoveryStatus msg;
          msg.pose_stamped = current_position;
          msg.current_recovery_number = static_cast<uint16_t>(recovery_index_);
          msg.total_number_of_recoveries = static_cast<uint16_t>(recovery_behaviors_.size());
          msg.recovery_behavior_name = recovery_behavior_names_[recovery_index_];
          recovery_status.send(msg);

          recovery_behaviors_[recovery_index_]->start(time.now);
          recovering_ = true;
        }

        std::optional<geometry_msgs::Twist> recovery_cmd;
        if (!recovery_behaviors_[recovery_index_]->step(time.now, recovery_cmd)) {
          cmd_out_ = recovery_cmd;
          break;
        }
        recovering_ = false;
        // upstream's rotation left the base on its last command (a base's own timeout stopped it)
        publishZeroVelocity();

        // we at least want to give the robot some time to stop oscillating after executing the behavior
        last_oscillation_reset_ = time.now;

        // we'll check if the recovery behavior actually worked
        HYPHA_LOG_DEBUG("Going back to planning state");
        last_valid_plan_ = time.now;
        planning_retries_ = 0;
        state_ = MoveBaseState::PLANNING;

        // update the index of the next recovery behavior that we'll try
        recovery_index_++;
      } else {
        HYPHA_LOG_DEBUG("All recovery behaviors have failed, locking the planner and disabling it.");
        // disable the planner thread
        run_planner_ = false;

        HYPHA_LOG_DEBUG("Something should abort after this.");

        if (recovery_trigger_ == RecoveryTrigger::CONTROLLING_R) {
          HYPHA_LOG_ERROR("Aborting because a valid control could not be found. Even after executing all recovery behaviors");
          endGoal(move_base_msgs::MoveBaseStatus::ABORTED, "Failed to find a valid control. Even after executing recovery behaviors.");
        } else if (recovery_trigger_ == RecoveryTrigger::PLANNING_R) {
          HYPHA_LOG_ERROR("Aborting because a valid plan could not be found. Even after executing all recovery behaviors");
          endGoal(move_base_msgs::MoveBaseStatus::ABORTED, "Failed to find a valid plan. Even after executing recovery behaviors.");
        } else {
          HYPHA_LOG_ERROR("Aborting because the robot appears to be oscillating over and over. Even after executing all recovery behaviors");
          endGoal(move_base_msgs::MoveBaseStatus::ABORTED, "Robot is oscillating. Even after executing recovery behaviors.");
        }
        return true;
      }
      break;
  }

  // we aren't done yet
  return false;
}

// ---- the services

void MoveBaseNode::clearCostmapWindows(double size_x, double size_y)
{
  for (costmap_2d::Costmap2DRos* costmap : {planner_costmap_.get(), controller_costmap_.get()}) {
    geometry_msgs::PoseStamped global_pose;
    costmap->getRobotPose(global_pose, now_);

    const double x = global_pose.pose.position.x;
    const double y = global_pose.pose.position.y;
    std::vector<geometry_msgs::Point> clear_poly;
    geometry_msgs::Point pt;

    pt.x = x - size_x / 2;
    pt.y = y - size_y / 2;
    clear_poly.push_back(pt);

    pt.x = x + size_x / 2;
    pt.y = y - size_y / 2;
    clear_poly.push_back(pt);

    pt.x = x + size_x / 2;
    pt.y = y + size_y / 2;
    clear_poly.push_back(pt);

    pt.x = x - size_x / 2;
    pt.y = y + size_y / 2;
    clear_poly.push_back(pt);

    costmap->getCostmap()->setConvexPolygonCost(clear_poly, costmap_2d::FREE_SPACE);
  }
}

void MoveBaseNode::clearCostmaps()
{
  controller_costmap_->resetLayers();
  planner_costmap_->resetLayers();
}

bool MoveBaseNode::planService(const nav_msgs::GetPlan::Request& req, nav_msgs::GetPlan::Response& resp)
{
  if (active_) {
    HYPHA_LOG_ERROR("move_base must be in an inactive state to make a plan for an external user");
    return false;
  }

  // get the starting pose of the robot
  geometry_msgs::PoseStamped start;
  if (req.start.header.frame_id.empty()) {
    geometry_msgs::PoseStamped global_pose;
    if (!planner_costmap_->getRobotPose(global_pose, now_)) {
      HYPHA_LOG_ERROR("move_base cannot make a plan for you because it could not get the start pose of the robot");
      return false;
    }
    start = global_pose;
  } else {
    start = req.start;
  }

  if (make_plan_clear_costmap_) {
    // update the copy of the costmap the planner uses
    clearCostmapWindows(2 * clearing_radius_, 2 * clearing_radius_);
  }

  // first try to make a plan to the exact desired goal
  planner_->setTime(now_);
  std::vector<geometry_msgs::PoseStamped> global_plan;
  if (!planner_->makePlan(start, req.goal, global_plan) || global_plan.empty()) {
    HYPHA_LOG_DEBUG("Failed to find a plan to exact goal of ({:.2f}, {:.2f}), searching for a feasible goal within tolerance",
                    req.goal.pose.position.x, req.goal.pose.position.y);

    // search outwards for a feasible goal within the specified tolerance
    geometry_msgs::PoseStamped p;
    p = req.goal;
    bool found_legal = false;
    float resolution = planner_costmap_->getCostmap()->getResolution();
    float search_increment = resolution * 3.0;
    if (req.tolerance > 0.0 && req.tolerance < search_increment)
      search_increment = req.tolerance;
    for (float max_offset = search_increment; max_offset <= req.tolerance && !found_legal; max_offset += search_increment) {
      for (float y_offset = 0; y_offset <= max_offset && !found_legal; y_offset += search_increment) {
        for (float x_offset = 0; x_offset <= max_offset && !found_legal; x_offset += search_increment) {
          // don't search a088 points that are not on the edge of the square
          if (x_offset < max_offset - 1e-9 && y_offset < max_offset - 1e-9)
            continue;

          for (float y_mult = -1.0; y_mult <= 1.0 + 1e-9 && !found_legal; y_mult += 2.0) {
            // skip over duplicate points
            if (y_offset < 1e-9 && y_mult < -1.0 + 1e-9)
              continue;

            for (float x_mult = -1.0; x_mult <= 1.0 + 1e-9 && !found_legal; x_mult += 2.0) {
              if (x_offset < 1e-9 && x_mult < -1.0 + 1e-9)
                continue;

              p.pose.position.y = req.goal.pose.position.y + y_offset * y_mult;
              p.pose.position.x = req.goal.pose.position.x + x_offset * x_mult;

              if (planner_->makePlan(start, p, global_plan)) {
                if (!global_plan.empty()) {
                  if (make_plan_add_unreachable_goal_) {
                    // adding the (unreachable) original goal to the end of the global plan, in case the local planner can get you there
                    // (the reachable goal should have been added by the global planner)
                    global_plan.push_back(req.goal);
                  }

                  found_legal = true;
                  HYPHA_LOG_DEBUG("Found a plan to point ({:.2f}, {:.2f})", p.pose.position.x, p.pose.position.y);
                  break;
                }
              } else {
                HYPHA_LOG_DEBUG("Failed to find a plan to point ({:.2f}, {:.2f})", p.pose.position.x, p.pose.position.y);
              }
            }
          }
        }
      }
    }
  }

  // copy the plan into a message to send out
  resp.plan.poses = global_plan;
  resp.plan.header.frame_id = planner_costmap_->getGlobalFrameID();
  resp.plan.header.stamp = hypha::toRosTime(now_);
  return true;
}

// ---- the step

hypha::State MoveBaseNode::step(const hypha::CycleTime& time)
{
  now_ = time.now;
  cmd_out_.reset();
  status_out_.clear();

  if (odom.usable()) {
    base_odom_ = *odom;
  }

  // the services: each request is answered in the step that reads it
  for (auto& request : make_plan.requests()) {
    nav_msgs::GetPlan::Response response;
    if (planService(*request, response)) {
      request.reply(response);
    } else {
      request.refuse("make_plan failed: see the log");
    }
  }
  for (auto& request : navfn_make_plan.requests()) {
    // the service of the planner itself, with no check of the executive's state
    planner_->setTime(now_);
    nav_msgs::GetPlan::Response response;
    planner_->makePlanService(*request, response);
    request.reply(response);
  }
  for (auto& request : clear_costmaps.requests()) {
    clearCostmaps();
    request.reply(std_srvs::Empty::Response{});
  }

  feedCostmaps(time);
  updateCostmaps(time);

  // the action: a cancel, then a goal; of several goals in a step the newest wins
  for (const std_msgs::Empty& cancel_message : cancel.samples()) {
    (void)cancel_message;
    cancelGoal("Cancelled");
  }
  std::optional<geometry_msgs::PoseStamped> new_goal;
  for (const geometry_msgs::PoseStamped& message : goal.samples()) {
    new_goal = message;
  }
  if (new_goal.has_value()) {
    startGoal(*new_goal, time);
  }

  if (active_) {
    // the frame of the goal is the global frame of the costmap, unless the transform was not there yet
    if (stripSlash(goal_.header.frame_id) != planner_costmap_->getGlobalFrameID()) {
      goal_ = goalToGlobalFrame(goal_);
      if (stripSlash(goal_.header.frame_id) == planner_costmap_->getGlobalFrameID()) {
        recovery_index_ = 0;
        state_ = MoveBaseState::PLANNING;
        run_planner_ = true;
        current_goal.send(goal_);
        last_valid_control_ = time.now;
        last_valid_plan_ = time.now;
        last_oscillation_reset_ = time.now;
        planning_retries_ = 0;
      }
    }

    if (!executeCycle(time)) {
      // upstream's planner thread: it ran beside the controller
      planStep(time);
    }
  }

  publishStatus(time);
  return hypha::companions::stateOf(odom, "odometry");
}

void MoveBaseNode::publishStatus(const hypha::CycleTime& time)
{
  if (active_) {
    emitStatus(move_base_msgs::MoveBaseStatus::ACTIVE, "");
  }
  for (move_base_msgs::MoveBaseStatus& message : status_out_) {
    message.header.stamp = time.stamp;
    message.header.frame_id = planner_costmap_->getGlobalFrameID();
    message.base_position = base_position_;
    status.send(message);
  }
  if (cmd_out_.has_value()) {
    cmd_vel.send(*cmd_out_);
  }
}

}  // namespace move_base
