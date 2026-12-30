#pragma once

/// @file
/// Law: anything that flies the four aircraft. It is asked every 1 ms and says the thrusts of all rotors.
///
/// Everything a law is given comes from sensors, late and noisy, as on board. `own` is what each aircraft knows of itself at once; `formation` and `heard`
/// are what a central computer or another aircraft knows, `wire` seconds old. A law that is meant to run on each aircraft may use own[i]
/// for aircraft i only, and heard[j] for the others.

#include "slung_load/formation_pilot.h"
#include "slung_load/joint_filter.h"
#include "slung_load/uav_controller.h"

#include <array>
#include <optional>

namespace slung_load::lab {

struct Aircraft
{
  UavState              state;
  std::optional<double> tension;  ///< N; nothing when the load cell is silent or not believed
  Felt                  felt;     ///< its accelerometer and its rotor speeds
};

struct Sight
{
  double                  time;            ///< s
  std::array<Aircraft, 4> own;             ///< at `time`
  std::array<Aircraft, 4> heard;           ///< `wire` seconds old
  State                   formation;       ///< the load's estimator: load and cables
  double                  formation_time;  ///< s, of that estimate
  Outside                 outside;         ///< the load's mass and the wind, as estimated
  std::optional<Learnt>   learnt{};        ///< of JointFilter; nothing if the estimator does not know it (LoadFilter does not)
};

using Thrusts = std::array<Rotors, 4>;

class Law
{
public:
  virtual ~Law() = default;
  /// Once, before the flight: the plan starts at @p start. What is computed here does not count as time of the law.
  virtual void begin(const Vehicle& vehicle, const Plan& plan, double start) = 0;
  /// Called first some hundred times before the start, while everything is held still, then every 1 ms.
  virtual Thrusts step(const Sight& sight) = 0;
};

}  // namespace slung_load::lab
