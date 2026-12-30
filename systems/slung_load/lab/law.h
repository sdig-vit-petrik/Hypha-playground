#pragma once

/// @file
/// Law: anything that flies the four aircraft. It is asked every 1 ms and says the thrusts of all rotors.
///
/// Everything a law is given comes from sensors, late and noisy, as on board. `own` is what each aircraft knows of itself at once; `formation` and `heard`
/// are what a central computer or another aircraft knows, `wire` seconds old. A law that is meant to run on each aircraft may use own[i]
/// for aircraft i only, and heard[j] for the others.

#include "slung_load/formation_pilot.h"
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

/// What an estimator that has everything in one filter knows besides the formation. All of it is learnt from the samples of the sensors, and as old as the formation.
struct Learnt
{
  std::array<UavState, 4> uavs;
  std::array<double, 4>   tension;       ///< N, of its cable
  std::array<double, 4>   length;        ///< m, of each cable without a pull
  double                  give;          ///< m/N, of a cable
  Vec3                    push;          ///< on the load, that nothing else explains, N, world
  std::array<Vec3, 4>     uav_push;      ///< on each aircraft, that thrust, cable and the drag of the file do not explain, N, world
  std::array<double, 4>   strength;      ///< of the rotors, over that of the file
  double                  deviation;     ///< m, of the load's place, as the filter has it: the RMS of the three axes together
};

struct Sight
{
  double                  time;            ///< s
  std::array<Aircraft, 4> own;             ///< at `time`
  std::array<Aircraft, 4> heard;           ///< `wire` seconds old
  State                   formation;       ///< the load's estimator: load and cables
  double                  formation_time;  ///< s, of that estimate
  Outside                 outside;         ///< the load's mass and the wind, as estimated
  std::optional<Learnt>   learnt{};        ///< nothing if the estimator does not know it (LoadFilter does not)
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
