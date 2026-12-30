#pragma once

/// @file
/// CatchSim: the world of the game, one step of 1 ms at a time, with the kid in it, and /clock.
///
/// Until all three aircraft have sent speeds for their rotors it holds everything still, so that nothing falls while the nodes start.
///
///   in   aircraft1_rotors ..   slung_load_msgs/RotorSpeeds. A controller that is silent for silence_ms has its rotors stopped.
///   in   throw_now             std_msgs/Bool: the kid throws when it has had the ball for a second; true: where the aircraft do not get to.
/// What the sensors say:
///   out  aircraft1_imu ..      sensor_msgs/Imu, without an orientation. Every 2 ms.
///   out  aircraft1_counted ..  slung_load_msgs/RotorSpeeds, as the motors turn. Every 2 ms.
///   out  aircraft1_fix ..      slung_load_msgs/Fix. Every 20 ms.
///   out  ball_push             play_catch_msgs/BallPush. Every 5 ms.
///   out  sights                play_catch_msgs/Sights: how the aircraft see each other, every 20 ms and late.
///   out  ball_ranges           slung_load_msgs/Ranges: from the four stations to the ball, every 20 ms and late.
/// The truth, for whoever looks on:
///   out  aircraft1_odometry .. nav_msgs/Odometry: the centre of mass, the linear velocity in the world. Every 10 ms.
///   out  ball                  nav_msgs/Odometry. Every 10 ms.
///   out  net                   play_catch_msgs/Net. Every 20 ms.
///   out  score                 play_catch_msgs/Score, of each throw when it is over.

#include "play_catch/kid.h"
#include "play_catch/messages.h"
#include "play_catch/plant.h"
#include "play_catch/sensors.h"

#include <std_msgs/Bool.h>

#include "play_catch_msgs/BallPush.h"
#include "play_catch_msgs/Score.h"
#include "slung_load_msgs/Ranges.h"
#include "slung_load_msgs/RotorSpeeds.h"

#include <deque>

namespace play_catch {

class CatchSim final : public hypha::CycleNode
{
public:
  /// @throws hypha::ConfigError for a file or a value that is wrong
  CatchSim();

  // deques: a port is neither copied nor moved
  std::deque<hypha::Latest<slung_load_msgs::RotorSpeeds>> rotors;
  hypha::Latest<std_msgs::Bool>                           throw_now{*this, "throw_now", hypha::advisory};
  std::deque<hypha::Output<sensor_msgs::Imu>>             imu;
  std::deque<hypha::Output<slung_load_msgs::RotorSpeeds>> counted;
  std::deque<hypha::Output<slung_load_msgs::Fix>>         fix;
  std::deque<hypha::Output<nav_msgs::Odometry>>           odometry;
  hypha::Output<play_catch_msgs::BallPush>                ball_push{*this, "ball_push"};
  hypha::Output<slung_load_msgs::Ranges>                  ball_ranges{*this, "ball_ranges"};
  hypha::Output<play_catch_msgs::Sights>                  sights{*this, "sights"};
  hypha::Output<nav_msgs::Odometry>                       ball{*this, "ball"};
  hypha::Output<play_catch_msgs::Net>                     net{*this, "net", hypha::maxPayloadDynamic(8192)};
  hypha::Output<play_catch_msgs::Score>                   score{*this, "score"};

  hypha::State step(const hypha::CycleTime& time) override;

  const Plant& plant() const
  {
    return plant_;
  }

private:
  CatchSim(const Setup& setup, const Effects& effects);
  void move(const std::array<Rotors, kAircraft>& thrusts);
  void measure(const hypha::CycleTime& time);
  void show(const hypha::CycleTime& time);

  Setup    setup_;
  Plant    plant_;
  Sensors  sensors_;
  Kid      kid_;
  bool     flies_{false};
  size_t   scored_{0};
  uint64_t steps_{0};
};

}  // namespace play_catch
