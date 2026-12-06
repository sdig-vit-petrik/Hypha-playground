#pragma once

/// @file
/// MoveBaseNode: the move_base of ros-planning/navigation as one cycle, at `controller_frequency`.
///
///   in   /move_base_simple/goal  geometry_msgs/PoseStamped: a goal. A goal while one is active
///                                preempts it. (Upstream also had the actionlib goal, cancel, result
///                                and feedback: here the status topic carries the last two.)
///   in   /move_base/cancel       std_msgs/Empty: cancels the goal.
///   in   /odom                   nav_msgs/Odometry: the velocity of the robot, for the rollout planner.
///   in   one per observation source of the obstacle layers (a port named as the source, its topic in
///                                `[ports.inputs.<source>]`): sensor_msgs/LaserScan or PointCloud2, by the
///                                source's `data_type`.
///   in   /map                    nav_msgs/OccupancyGrid: for the static layers.
///   in   TF                      /tf and /tf_static, through a hypha::Transforms port.
///   out  /cmd_vel                geometry_msgs/Twist, in each step that commands the base.
///   out  /move_base/current_goal geometry_msgs/PoseStamped, latched.
///   out  /move_base/status       move_base_msgs/MoveBaseStatus: the goal's state, phase and feedback.
///   out  /move_base/recovery_status
///   out  /move_base/NavfnROS/plan, /move_base/TrajectoryPlannerROS/{global_plan,local_plan}  nav_msgs/Path
///   out  /move_base/{global,local}_costmap/costmap   nav_msgs/OccupancyGrid, at `publish_frequency`.
///   serves make_plan (nav_msgs/GetPlan) and clear_costmaps (std_srvs/Empty).
///
/// Upstream's planner thread runs in the step that needs a plan, after the controller's part of it:
/// a plan that takes longer than the period delays the commands of that step (navfn on 200 x 200
/// cells takes a few milliseconds).

#include <hypha/hypha.h>
#include <hypha/tf/transforms.h>

#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/GetPlan.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/Polygon.h>
#include <geometry_msgs/PolygonStamped.h>
#include <costmap_2d/VoxelGrid.h>
#include <map_msgs/OccupancyGridUpdate.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Empty.h>
#include <std_srvs/Empty.h>

#include <array>
#include <map>
#include <variant>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <base_local_planner/trajectory_planner_ros.h>
#include <costmap_2d/costmap_2d_ros.h>
#include <navfn/navfn_ros.h>

#include "move_base/recovery_behaviors.h"
#include "request_reply/request_reply.h"
#include "move_base_msgs/MoveBaseStatus.h"
#include "move_base_msgs/RecoveryStatus.h"

namespace move_base {

enum class MoveBaseState
{
  PLANNING,
  CONTROLLING,
  CLEARING
};

enum class RecoveryTrigger
{
  PLANNING_R,
  CONTROLLING_R,
  OSCILLATION_R
};

class MoveBaseNode final : public hypha::CycleNode
{
public:
  /// Reads the parameter file. @throws hypha::ConfigError for a value out of range, a layer or a
  /// recovery behavior of a type that is not ported, or a scan source the obstacle layers do not have.
  MoveBaseNode();
  ~MoveBaseNode() override;

  MoveBaseNode(const MoveBaseNode&) = delete;
  MoveBaseNode& operator=(const MoveBaseNode&) = delete;

  hypha::Arrivals<geometry_msgs::PoseStamped> goal{*this, "goal", hypha::optionalTopic, hypha::advisory, hypha::unsupervised};
  hypha::Arrivals<std_msgs::Empty>            cancel{*this, "cancel", hypha::optionalTopic, hypha::advisory, hypha::unsupervised};
  hypha::Latest<nav_msgs::Odometry>           odom{*this, "odom", hypha::advisory};
  hypha::Arrivals<nav_msgs::OccupancyGrid>    map{*this, "map", hypha::optionalTopic, hypha::advisory, hypha::unsupervised, hypha::perStep(2)};
  hypha::Arrivals<geometry_msgs::Polygon>     global_footprint{*this, "global_footprint", hypha::optionalTopic, hypha::advisory, hypha::unsupervised};
  hypha::Arrivals<geometry_msgs::Polygon>     local_footprint{*this, "local_footprint", hypha::optionalTopic, hypha::advisory, hypha::unsupervised};
  hypha::Transforms                           transforms{*this};

  hypha::Output<geometry_msgs::Twist>                cmd_vel{*this, "cmd_vel"};
  hypha::Output<geometry_msgs::PoseStamped>          current_goal{*this, "current_goal", hypha::latched, hypha::maxPayloadDynamic(kMaxSmallBytes)};
  hypha::Output<move_base_msgs::MoveBaseStatus>      status{*this, "status", hypha::latched, hypha::perStep(kMaxStatusPerStep), hypha::maxPayloadDynamic(kMaxSmallBytes)};
  hypha::Output<move_base_msgs::RecoveryStatus>      recovery_status{*this, "recovery_status", hypha::maxPayloadDynamic(kMaxSmallBytes)};
  // The plans and the grids are large messages of one publisher: the policy of an occupancy grid
  // (hypha::imageQos, 2 subscribers: a viewer and a recorder) and a bound on each.
  hypha::Output<nav_msgs::Path>                      plan{*this, "plan", hypha::imageQos, hypha::maxPayloadDynamic(kMaxPathBytes)};
  hypha::Output<nav_msgs::Path>                      global_plan{*this, "global_plan", hypha::imageQos, hypha::maxPayloadDynamic(kMaxPathBytes)};
  hypha::Output<nav_msgs::Path>                      local_plan{*this, "local_plan", hypha::imageQos, hypha::maxPayloadDynamic(kMaxPathBytes)};
  hypha::Output<nav_msgs::OccupancyGrid>             global_costmap{*this, "global_costmap", hypha::imageQos, hypha::maxPayloadDynamic(gridBound("global_costmap"))};
  hypha::Output<nav_msgs::OccupancyGrid>             local_costmap{*this, "local_costmap", hypha::imageQos, hypha::maxPayloadDynamic(gridBound("local_costmap"))};

  hypha::Output<map_msgs::OccupancyGridUpdate>       global_costmap_updates{*this, "global_costmap_updates", hypha::imageQos, hypha::maxPayloadDynamic(gridBound("global_costmap"))};
  hypha::Output<map_msgs::OccupancyGridUpdate>       local_costmap_updates{*this, "local_costmap_updates", hypha::imageQos, hypha::maxPayloadDynamic(gridBound("local_costmap"))};
  // the voxel layers': for a viewer, with the table of a topic only
  hypha::Output<costmap_2d::VoxelGrid>               global_voxel_grid{*this, "global_voxel_grid", hypha::optionalTopic, hypha::imageQos, hypha::maxPayloadDynamic(4 * gridBound("global_costmap"))};
  hypha::Output<costmap_2d::VoxelGrid>               local_voxel_grid{*this, "local_voxel_grid", hypha::optionalTopic, hypha::imageQos, hypha::maxPayloadDynamic(4 * gridBound("local_costmap"))};
  hypha::Output<sensor_msgs::PointCloud2>            global_clearing_endpoints{*this, "global_clearing_endpoints", hypha::optionalTopic, hypha::cloudQos, hypha::maxPayloadDynamic(16 * gridBound("global_costmap"))};
  hypha::Output<sensor_msgs::PointCloud2>            local_clearing_endpoints{*this, "local_clearing_endpoints", hypha::optionalTopic, hypha::cloudQos, hypha::maxPayloadDynamic(16 * gridBound("local_costmap"))};
  hypha::Output<geometry_msgs::PolygonStamped>       global_published_footprint{*this, "global_published_footprint", hypha::maxPayloadDynamic(kMaxSmallBytes)};
  hypha::Output<geometry_msgs::PolygonStamped>       local_published_footprint{*this, "local_published_footprint", hypha::maxPayloadDynamic(kMaxSmallBytes)};
  // for a viewer, with the table of a topic only: navfn's `potential` of cells (4 floats each) and the rollout planner's `cost_cloud` (7)
  hypha::Output<sensor_msgs::PointCloud2>            potential{*this, "potential", hypha::optionalTopic, hypha::cloudQos, hypha::maxPayloadDynamic(16 * gridBound("global_costmap"))};
  hypha::Output<sensor_msgs::PointCloud2>            cost_cloud{*this, "cost_cloud", hypha::optionalTopic, hypha::cloudQos, hypha::maxPayloadDynamic(28 * gridBound("local_costmap"))};

  // the services, as request and reply topics (ports/request_reply)
  request_reply::Server<nav_msgs::GetPlan> navfn_make_plan{*this, "navfn_make_plan"};
  request_reply::Server<nav_msgs::GetPlan> make_plan{*this, "make_plan"};
  request_reply::Server<std_srvs::Empty>   clear_costmaps{*this, "clear_costmaps"};

  /// A step sends at most this many statuses: a preempted goal, an invalid one, the one that begins...
  static constexpr uint32_t kMaxStatusPerStep = 4;
  /// The most a pose, a status or a recovery status may take: a few strings of frame and name.
  static constexpr uint64_t kMaxSmallBytes = 4096;
  /// The most a path may take: a pose is some 110 bytes, so this holds some 4,500 of them.
  static constexpr uint64_t kMaxPathBytes = 512ULL * 1024;
  /// The most the grid of a costmap with a static layer may take: the bound of the map of map_server.
  static constexpr uint64_t kMaxStaticGridBytes = 4ULL * 1024 * 1024;

  /// The bound of the grid of a costmap: its cells, or kMaxStaticGridBytes when a static layer
  /// sets its size from the map.
  static uint64_t gridBound(const std::string& costmap);

  using LaserPort = hypha::Arrivals<sensor_msgs::LaserScan>;
  using CloudPort = hypha::Arrivals<sensor_msgs::PointCloud2>;

  /// The input of an observation source, by the name of the source; none when it is of the other type.
  LaserPort* laserPort(const std::string& source)
  {
    const auto found = laser_ports_.find(source);
    return found == laser_ports_.end() ? nullptr : found->second.get();
  }
  CloudPort* cloudPort(const std::string& source)
  {
    const auto found = cloud_ports_.find(source);
    return found == cloud_ports_.end() ? nullptr : found->second.get();
  }

  void step(const hypha::CycleTime& time) override;

  // The state, for the tests.
  bool goalActive() const
  {
    return active_;
  }
  MoveBaseState state() const
  {
    return state_;
  }
  costmap_2d::Costmap2DRos& plannerCostmap()
  {
    return *planner_costmap_;
  }
  costmap_2d::Costmap2DRos& controllerCostmap()
  {
    return *controller_costmap_;
  }

private:
  struct PendingScan
  {
    std::string source;
    std::variant<sensor_msgs::LaserScan, sensor_msgs::PointCloud2> data;
    std::array<bool, 2> done{false, false};  ///< by costmap: the global one, the local one
  };

  // ---- the action: one goal at a time
  void startGoal(const geometry_msgs::PoseStamped& new_goal, const hypha::CycleTime& time);
  void endGoal(uint8_t state, const std::string& text);
  void cancelGoal(const std::string& text);
  bool executeCycle(const hypha::CycleTime& time);
  void planStep(const hypha::CycleTime& time);
  void resetState();
  void publishZeroVelocity();

  // ---- what upstream's callbacks did
  static bool isQuaternionValid(const geometry_msgs::Quaternion& q);
  geometry_msgs::PoseStamped goalToGlobalFrame(const geometry_msgs::PoseStamped& goal_pose_msg);
  bool makePlan(const geometry_msgs::PoseStamped& goal, std::vector<geometry_msgs::PoseStamped>& plan);
  bool planService(const nav_msgs::GetPlan::Request& req, nav_msgs::GetPlan::Response& resp);
  void clearCostmapWindows(double size_x, double size_y);
  void clearCostmaps();

  // ---- the inputs of the costmaps
  void feedCostmaps(const hypha::CycleTime& time);
  void updateCostmaps(const hypha::CycleTime& time);
  std::optional<costmap_2d::Costmap2DRos::TimedTransform> lookupTimed(const std::string& target, const std::string& source, hypha::Time stamp) const;
  std::optional<Transform> lookupTransform(const std::string& target, const std::string& source, hypha::Time stamp) const;

  void loadRecoveryBehaviors();
  void publishStatus(const hypha::CycleTime& time);
  void emitStatus(uint8_t state, const std::string& text);

  // parameters
  double planner_frequency_, controller_frequency_, planner_patience_, controller_patience_;
  int max_planning_retries_;
  double oscillation_timeout_, oscillation_distance_;
  bool make_plan_clear_costmap_, make_plan_add_unreachable_goal_;
  double circumscribed_radius_, clearing_radius_, conservative_reset_dist_;
  bool shutdown_costmaps_, clearing_rotation_allowed_, recovery_behavior_enabled_;

  std::unique_ptr<costmap_2d::Costmap2DRos> planner_costmap_;     // "global_costmap"
  std::unique_ptr<costmap_2d::Costmap2DRos> controller_costmap_;  // "local_costmap"
  std::unique_ptr<navfn::NavfnROS> planner_;
  std::unique_ptr<base_local_planner::TrajectoryPlannerROS> tc_;
  std::vector<std::unique_ptr<RecoveryBehavior>> recovery_behaviors_;
  std::vector<std::string> recovery_behavior_names_;

  // state
  hypha::Time now_;
  bool active_{false};
  geometry_msgs::PoseStamped goal_;
  MoveBaseState state_{MoveBaseState::PLANNING};
  RecoveryTrigger recovery_trigger_{RecoveryTrigger::PLANNING_R};
  size_t recovery_index_{0};
  bool recovering_{false};
  bool run_planner_{false};
  bool new_global_plan_{false};
  std::vector<geometry_msgs::PoseStamped> latest_plan_;
  geometry_msgs::PoseStamped oscillation_pose_;
  geometry_msgs::PoseStamped base_position_;
  hypha::Time last_valid_plan_, last_valid_control_, last_oscillation_reset_, next_plan_at_;
  uint32_t planning_retries_{0};
  nav_msgs::Odometry base_odom_;
  std::deque<PendingScan> pending_;
  std::map<std::string, std::unique_ptr<LaserPort>> laser_ports_;
  std::map<std::string, std::unique_ptr<CloudPort>> cloud_ports_;

  // what this step sends
  std::optional<geometry_msgs::Twist> cmd_out_;
  std::vector<move_base_msgs::MoveBaseStatus> status_out_;
};

}  // namespace move_base
