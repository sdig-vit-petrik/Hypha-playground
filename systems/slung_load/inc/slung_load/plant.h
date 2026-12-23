#pragma once

/// @file
/// Plant: the load and the four aircraft as rigid bodies in MuJoCo, and the forces between them, which are computed here: a
/// cable is a spring and a damper that can only pull, and the rotors push along the z of their aircraft. The Effects are what
/// sets a real flight apart from that; each can be left out.

#include "slung_load/random.h"
#include "slung_load/uav_controller.h"

#include <mujoco/mujoco.h>

#include <memory>
#include <optional>
#include <string>

namespace slung_load {

/// Something that lasts from one time to another, counted from the first step of the plant.
struct Spell
{
  double from{0.0}, until{0.0};
  Vec3   what{Vec3::Zero()};
};

inline bool lasts(const std::optional<Spell>& spell, double time)
{
  return spell && time >= spell->from - 1e-9 && time < spell->until - 1e-9;
}

/// A load cell that says factor * tension + offset from one time to another.
struct Lie
{
  double from{0.0}, until{0.0};
  double factor{1.0}, offset{0.0};  ///< offset in N
};

struct Effects
{
  bool     rotor_lag{false};
  bool     drag{true};
  bool     noise{false};      ///< of the sensors (sensors.h)
  bool     mismatch{false};   ///< the plant is not quite the vehicle of the file
  bool     wind{false};       ///< only felt with drag
  unsigned seed{1};           ///< of all that is drawn

  double wind_mean{2.0}, wind_turbulence{0.5};      ///< m/s, horizontal, and RMS of each axis
  double wind_time{2.0};                            ///< s, over which the turbulence is alike
  double stiffness_most{2.0};                       ///< the cables are between 1 and this times as stiff
  double length_off{0.01};                          ///< m, of each cable, at most
  double mass_off{0.05}, thrust_off{0.05};          ///< parts, of the load and of the rotors of each aircraft, at most

  double wake{0.0};       ///< of the air that the rotors blow down, in times of what was measured
  double inflow{0.0};     ///< of the thrust that a rotor loses to air that comes along its axis, in times of blade theory
  double drift{0.0}, drift_time{2.0};  ///< m RMS of each axis, by which the fixes of an aircraft are off, and s over which that is alike
  double shared{0.0};  ///< the part of the drift's variance that is the same for all four
  double calibrated{0.02};             ///< without a load cell: parts, by which the strength of the rotors is known at most
  bool   no_cell{false};               ///< the pull is what the accelerometer and the speeds of the rotors make of it

  std::optional<Spell> push{};  ///< N on the load, at its middle
  std::optional<Spell> gust{};  ///< m/s, on top of the wind, on all
  std::optional<Spell> knock{};  ///< N on the first aircraft, at its middle
  std::optional<Lie>   cell{};   ///< of the first aircraft
};

class Plant
{
public:
  static constexpr double kStep = 0.001;

  /// @throws std::runtime_error for a model that does not load, or has not the bodies load and uav1 to uav4.
  Plant(const Vehicle& vehicle, const std::string& model_file, const Effects& effects = {});

  /// Places everything as the formation has it, with the tensions in the measure of the load's true mass, each aircraft tilted as its cable asks at rest, its nose along x.
  void reset(const State& formation);
  /// One step of 1 ms. The thrusts are commands: what they would be at once with the rotors of the file.
  void step(const std::array<Rotors, kUavs>& thrusts);

  /// The truth, as the model of the MPC has it. The angular accelerations of the cables are left at zero.
  State    formation() const;
  UavState uav(int i) const;
  double   tension(int i) const;
  double   time() const;         ///< s, since the first step
  double   length(int i) const;  ///< from hook to hook
  Rotors   rotorSpeeds(int i) const;
  /// Of the load (0) or an aircraft (1 to 4) in the last step: all forces but gravity over the mass, in its own frame.
  Vec3     specificForce(int body) const;

  // What was drawn, for scoring.
  double loadMass() const
  {
    return load_mass_;
  }
  double thrustFactor(int i) const
  {
    return thrust_factor_[i];
  }
  /// Of the air at a place, but for what aircraft i blows itself.
  Vec3 air(const Vec3& place, int i) const;
  const Vec3& wind() const
  {
    return wind_;
  }

private:
  struct Body
  {
    int  id;
    int  qpos, dof;
    Vec3 position, velocity, rate;  ///< world, world, body
    Eigen::Quaterniond attitude;
  };
  struct Cable
  {
    Vec3   direction;  ///< from the aircraft's hook to the load's
    Vec3   rate;       ///< angular velocity
    double tension;
  };
  Body  body(int index) const;  ///< 0: the load, then the aircraft
  Cable cable(int i) const;

  Vehicle                                               vehicle_;
  Effects                                               effects_;
  Random                                                random_;
  double                                                stiffness_, load_mass_;
  std::array<double, kUavs>                             lengths_, thrust_factor_;
  long                                                  steps_{0};
  Vec3                                                  wind_mean_{Vec3::Zero()}, gust_{Vec3::Zero()}, wind_{Vec3::Zero()};
  std::array<Rotors, kUavs>                             speeds_{};
  std::array<Vec3, kUavs + 1>                           specific_force_;
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)>   data_{nullptr, mj_deleteData};
  std::array<int, kUavs + 1>                          ids_{};
};

}  // namespace slung_load
