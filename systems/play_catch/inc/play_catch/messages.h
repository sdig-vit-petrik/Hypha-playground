#pragma once

/// @file
/// The ball and the net as messages, and back. What a single aircraft sends and hears is in slung_load/aircraft_messages.h.

#include "play_catch/ball_tracker.h"
#include "play_catch/heights.h"

#include "slung_load/aircraft_messages.h"

#include "play_catch_msgs/BallState.h"
#include "play_catch_msgs/Sights.h"
#include "play_catch_msgs/Net.h"

#include <optional>
#include <vector>

namespace play_catch {

struct TrackedBall
{
  BallState               ball;  ///< but for `since`, which the message has not
  std::optional<Crossing> meet;
};

play_catch_msgs::Sights toMessage(const Sights& sights);
/// Of the time of its stamp.
Sights fromMessage(const play_catch_msgs::Sights& message);
play_catch_msgs::BallState toMessage(const BallState& ball, const std::optional<Crossing>& meet);
/// Nothing if one of its values is not finite.
std::optional<TrackedBall> fromMessage(const play_catch_msgs::BallState& message);

play_catch_msgs::Net toMessage(const std::vector<Vec3>& net, int edges);

}  // namespace play_catch
