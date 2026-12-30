#pragma once

/// @file
/// Planner: how the net is to be held, as a path for each aircraft: by CatchPlanner or, if the parameter file names a network or a stroke, by
/// FlowPlanner.
///
///   in   ball                   play_catch_msgs/BallState. The trigger, every 20 ms.
///   in   aircraft1_odometry ..  nav_msgs/Odometry, of each aircraft by its own estimate. Without one of them nothing is planned.
///   in   aircraft1_pull ..      geometry_msgs/Vector3Stamped: what the net pulls each. Without one of them a stroke is not guided.
///   in   sights                 play_catch_msgs/Sights: how the aircraft see each other (heights.h). It counts with `cameras = true`.
///   out  aircraft1_path ..      slung_load_msgs/HookTrajectory: of its centre of mass; the pull is not used
///   out  lies                   geometry_msgs/PointStamped: where the ball lies in the net, while it does and is still. FlowPlanner never says it.
///   out  phase                  std_msgs/String, latched: waiting, catching, holding, throwing; or waiting, flowing

#include "play_catch/catch_planner.h"
#include "play_catch/flow_planner.h"
#include "play_catch/messages.h"

#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <std_msgs/String.h>

#include <deque>
#include <string>
#include <variant>

namespace play_catch {

class Planner final : public hypha::CycleNode
{
public:
  /// @throws hypha::ConfigError for a file or a value that is wrong
  Planner();

  hypha::Arrivals<play_catch_msgs::BallState>                ball{*this, "ball", hypha::newestOnly};
  std::deque<hypha::Latest<nav_msgs::Odometry>>              odometry;
  std::deque<hypha::Latest<geometry_msgs::Vector3Stamped>>   pulls;
  hypha::Latest<play_catch_msgs::Sights>                     sights{*this, "sights", hypha::advisory};
  std::deque<hypha::Output<slung_load_msgs::HookTrajectory>> paths;
  hypha::Output<geometry_msgs::PointStamped>                 lies{*this, "lies"};
  hypha::Output<std_msgs::String>                            phase{*this, "phase", hypha::latched};

  hypha::State step(const hypha::CycleTime& time) override;

private:
  /// Sends the phase if it is a new one.
  void say(const char* now);

  Setup                                   setup_;
  std::variant<CatchPlanner, FlowPlanner> planner_;
  bool                                    cameras_;
  Heights                                 heights_;
  std::string                             said_;
  bool                                    blind_{false};  ///< a stroke is flown without the pulls that guide it
};

}  // namespace play_catch
