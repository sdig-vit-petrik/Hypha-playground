#pragma once

/// @file
/// Planner: how the net is to be held (CatchPlanner), as a path for each aircraft.
///
///   in   ball                   play_catch_msgs/BallState. The trigger, every 20 ms.
///   in   aircraft1_odometry ..  nav_msgs/Odometry, of each aircraft by its own estimate. Without one of them nothing is planned.
///   out  aircraft1_path ..      slung_load_msgs/HookTrajectory: of its centre of mass; the pull is not used
///   out  lies                   geometry_msgs/PointStamped: where the ball lies in the net, while it does and is still
///   out  phase                  std_msgs/String, latched: waiting, catching, holding, throwing

#include "play_catch/catch_planner.h"
#include "play_catch/messages.h"

#include <geometry_msgs/PointStamped.h>
#include <std_msgs/String.h>

#include <deque>
#include <optional>

namespace play_catch {

class Planner final : public hypha::CycleNode
{
public:
  /// @throws hypha::ConfigError for a file or a value that is wrong
  Planner();

  hypha::Arrivals<play_catch_msgs::BallState>                ball{*this, "ball", hypha::newestOnly};
  std::deque<hypha::Latest<nav_msgs::Odometry>>              odometry;
  std::deque<hypha::Output<slung_load_msgs::HookTrajectory>> paths;
  hypha::Output<geometry_msgs::PointStamped>                 lies{*this, "lies"};
  hypha::Output<std_msgs::String>                            phase{*this, "phase", hypha::latched};

  void step(const hypha::CycleTime& time) override;

private:
  Setup                setup_;
  CatchPlanner         planner_;
  std::optional<Phase> said_;
};

}  // namespace play_catch
