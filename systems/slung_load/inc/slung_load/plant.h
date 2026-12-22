#pragma once

/// @file
/// Plant: the load and the four aircraft as rigid bodies in MuJoCo, and the forces between them, which are computed here: a
/// cable is a spring and a damper that can only pull, and the rotors push along the z of their aircraft.

#include "slung_load/uav_controller.h"

#include <mujoco/mujoco.h>

#include <memory>
#include <string>

namespace slung_load {

class Plant
{
public:
  static constexpr double kStep = 0.001;

  /// @throws std::runtime_error for a model that does not load, or has not the bodies load and uav1 to uav4.
  Plant(const Vehicle& vehicle, const std::string& model_file);

  /// Places everything as the formation has it, each aircraft tilted as its cable asks at rest, its nose along x.
  void reset(const State& formation);
  /// One step of 1 ms with these thrusts of the rotors.
  void step(const std::array<Rotors, kUavs>& thrusts);

  /// The truth, as the model of the MPC has it. The angular accelerations of the cables are left at zero.
  State    formation() const;
  UavState uav(int i) const;
  double   tension(int i) const;

  const mjModel* model() const
  {
    return model_.get();
  }
  const mjData* data() const
  {
    return data_.get();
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
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)>   data_{nullptr, mj_deleteData};
  std::array<int, kUavs + 1>                          ids_{};
};

}  // namespace slung_load
