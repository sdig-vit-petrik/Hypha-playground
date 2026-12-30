#pragma once

/// @file
/// AircraftController: takes one aircraft along its path by the thrusts of its four rotors. What the net pulls it finds out
/// itself: from its accelerometer, less what its rotors give.

#include "play_catch/course.h"

#include <optional>
#include <string>

namespace play_catch {

struct Gains
{
  double position, velocity;     ///< 1/s^2, 1/s
  double tilt, tilt_rate;        ///< 1/s^2, 1/s
  double heading, heading_rate;  ///< 1/s^2, 1/s
  double pull_time;              ///< s
  double rotor_time;             ///< s: so quickly the rotors are made to follow, by asking more of them than is wanted

  /// [gains] of config/flight.toml. @throws hypha::ConfigError
  static Gains load(const std::string& path);
};

/// What tells how much it is pulled.
struct Felt
{
  Vec3   accelerometer;  ///< m/s^2, body
  Rotors rotor_speeds;   ///< rad/s, counted
};

class AircraftController
{
public:
  /// Of aircraft @p i, which differ only in where they are tied to the net.
  AircraftController(const Setup& setup, const Gains& gains, int i) : vehicle_(setup.aircraft), gains_(gains)
  {
    vehicle_.uav_hook = setup.hookOf(i);
  }

  /// The path from now on, whatever its start; past its end it stands still there.
  void follow(const Path& path)
  {
    path_ = path;
  }
  /// The thrusts of the rotors; nothing before there is a path. Without @p felt the pull is as it was.
  std::optional<Rotors> step(double time, const UavState& state, const std::optional<Felt>& felt);

  /// What pulls on it beside its weight and its rotors, N, world.
  const Vec3& pull() const
  {
    return pull_;
  }

private:
  /// The force its rotors would have to give on the path without any error or pull.
  Vec3 forceAt(double time) const;

  slung_load::Vehicle   vehicle_;
  Gains                 gains_;
  std::optional<Path>   path_;
  Vec3                  pull_{Vec3::Zero()};
  std::optional<double> time_;
};

}  // namespace play_catch
