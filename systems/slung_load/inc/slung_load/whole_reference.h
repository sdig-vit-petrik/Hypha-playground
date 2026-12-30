#pragma once

/// @file
/// Reference: what WholeLaw flies along. For every time it says where all should be, the commands that keep it there, and the gain that brings it back. The law does
/// not ask where these come from: a Design has them from a pass over a whole plan, a HoverTable from formations at rest along a slow way.

#include "slung_load/whole_model.h"

namespace slung_load::whole {

struct Knot
{
  World    x;
  Commands u{Commands::Zero()};
};

struct Gain
{
  Eigen::Matrix<float, kU, kX> x;
  Eigen::Matrix<float, kU, kP> d;
};

class Reference
{
public:
  virtual ~Reference() = default;
  /// Before the start where it begins, and after the end where that is.
  virtual Knot at(double time) const = 0;
  /// @p gentle: from 0, the one that holds the load as tightly as it can, to 1, the one that lets go before it does harm.
  virtual Gain gainAt(double time, double gentle = 0) const = 0;
  virtual const Model&   model() const = 0;
  virtual const Unknown& base(double time) const = 0;  ///< what it takes for granted
};

/// The size of an error that costs one. (Bryson's rule)
struct Weights
{
  double load_p = 0.01, load_v = 0.3, load_tilt = 0.3, load_rate = 2.0;
  double uav_p = 0.15, uav_v = 0.6, uav_tilt = 0.3, uav_rate = 3.0;
  double tension = 3.0;  // N, of a cable against the plan: a load is held by where the aircraft are, but how they share it must not drift
  double thrust = 8.0, torque = 1.0;                // against the reference
  double thrust_slew = 4.0, torque_slew = 0.7;  // a command against what the rotors give: how fast that changes, times the lag
  double gentle = 0.05;          // m, the load's place in the second gain, for when less is certain
  double force_time = 3.0;  // s, that a force on the load is taken to last
  // of a formation that has lost an aircraft
  double left_load_p = 0.03, left_uav_p = 0.3, left_force_time = 0.5;
  double left_uav_free = 1.0;  // m, the same while the motion is sought
  double left_apart = 1.4;  // m, between two aircraft: more than a plan needs, since they get there in a hurry
  double left_most = 4.0;  // m/s^2, that the load is asked for at most when an aircraft hangs on it
  double left_aside = 0.8;  // m, by which an aircraft that is free makes room
};

/// What a small change does in one step of kDesignStep.
struct Slopes
{
  Eigen::Matrix<double, kX, kX> x;
  Eigen::Matrix<double, kX, kU> u;
  Eigen::Matrix<double, kX, kP> d;
  Eigen::Matrix<double, 4, kX>  pull_x;  ///< of the four tensions
  Eigen::Matrix<double, 4, kP>  pull_d;
};
inline constexpr double kDesignStep = 0.005;  // s
inline constexpr int    kInnerSteps = 3;      // of the model in one of these

Eigen::Vector4d tensions(const Model& model, const World& x, const Unknown& d);
/// @p quick: differences to one side; good enough while a motion is sought.
Slopes slopes(const Model& model, const Knot& at, const Unknown& base, bool quick = false);
/// The cost of an error, of a command against the reference, and of a command against what the rotors give.
void costs(const Weights& weights, Error& q, Commands& r, Commands& slew);

}  // namespace slung_load::whole
