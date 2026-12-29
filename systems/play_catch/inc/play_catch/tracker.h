#pragma once

/// @file
/// Tracker: where the ball is and where it comes down (BallTracker).
///
///   in   push    play_catch_msgs/BallPush. The trigger, every 5 ms.
///   in   ranges  slung_load_msgs/Ranges: from the four stations, late, with the time at which they were measured
///   in   lies    geometry_msgs/PointStamped: where the planner knows it to lie in the net
///   out  state   play_catch_msgs/BallState, every 20 ms, with the stations or without

#include "play_catch/messages.h"

#include <geometry_msgs/PointStamped.h>

#include "play_catch_msgs/BallPush.h"
#include "slung_load_msgs/Ranges.h"

namespace play_catch {

class Tracker final : public hypha::CycleNode
{
public:
  /// @throws hypha::ConfigError for a file or a value that is wrong
  Tracker();

  hypha::Arrivals<play_catch_msgs::BallPush>  push{*this, "push"};
  hypha::Arrivals<slung_load_msgs::Ranges>    ranges{*this, "ranges"};
  hypha::Latest<geometry_msgs::PointStamped>  lies{*this, "lies", hypha::advisory};
  hypha::Output<play_catch_msgs::BallState>   state{*this, "state"};

  hypha::State step(const hypha::CycleTime& time) override;

private:
  Setup       setup_;
  BallTracker tracker_;
  long        pushes_{0};
};

}  // namespace play_catch
