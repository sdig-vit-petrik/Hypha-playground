#pragma once

/// @file
/// Sensors: what the aircraft and the ball can measure of the plant. Without noise they say the truth, but late all the same.

#include "play_catch/ball_tracker.h"
#include "play_catch/heights.h"
#include "play_catch/plant.h"

#include "slung_load/measurements.h"

#include <deque>

namespace play_catch {

struct TimedRanges
{
  double time;  ///< when they were measured
  Ranges ranges;
};

class Sensors
{
public:
  Sensors(const Plant& plant, const Setup& setup, const Effects& effects);

  // Each call is a sample, with a noise of its own.
  slung_load::Imu imu(int i);
  /// Of an aircraft. Its error in position wanders, and is to be asked for every kFixEvery.
  slung_load::Fix fix(int i);
  /// The rotors are counted, not measured: there is no noise.
  Rotors rotorSpeeds(int i) const
  {
    return plant_.rotorSpeeds(i);
  }
  /// How hard anything but gravity pushes the ball, m/s^2. How the ball lies nobody knows, so there is no direction.
  double ballPush();
  /// Measures now, and gives what has arrived by now: nothing at first.
  std::optional<TimedRanges> ranges();
  /// How the aircraft see each other: as ranges(). It draws from a generator of its own, so that whoever does not look has the same game.
  std::optional<Sights> sights();

  static constexpr double kFixEvery = 0.02;

private:
  const Plant&                plant_;
  Setup                       setup_;
  slung_load::SensorNoise     noise_;
  double                      range_noise_;
  slung_load::Random          random_;
  std::array<Vec3, kAircraft> gyro_bias_, accelerometer_bias_, wander_;
  double                      ball_bias_;
  Ranges                      range_bias_;
  std::deque<TimedRanges>     underway_;
  double                      sight_noise_;
  slung_load::Random          sight_random_;
  std::array<double, kAircraft> sight_bias_;
  std::deque<Sights>          pictures_;
};

}  // namespace play_catch
