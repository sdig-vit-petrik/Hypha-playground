#pragma once

/// @file
/// FormationPilot: from what is measured of the formation and the plan it is on, the trajectories of the four aircraft.
///
/// A solve takes time, so each is made for one step later than its measurement: the state is moved there with the inputs that
/// are in force until then, and the trajectories start there.

#include "slung_load/formation_mpc.h"
#include "slung_load/plan.h"
#include "slung_load/trajectory.h"

#include <array>
#include <optional>

namespace slung_load {

class FormationPilot
{
public:
  using Trajectories = std::array<HookTrajectory, kUavs>;

  explicit FormationPilot(const Vehicle& vehicle) : vehicle_(vehicle) {}

  /// @param now       the time of this step
  /// @param measured  the formation at the time @p stamp, not later than now; the angular accelerations of the cables in it
  ///                  are not read, since nothing measures them, and the tensions count in part
  /// @param plan      what to fly, from the time @p plan_start on
  /// @param outside   as far as it is known
  /// @return nothing when the solver failed: the aircraft go on along the trajectories they have
  std::optional<Trajectories> step(double now, double stamp, State measured, const Plan& plan, double plan_start,
                                   const Outside& outside);

  const FormationMpc::Solution& solution() const
  {
    return solution_;
  }

private:
  State predict(State x, double from, double to, const Outside& outside) const;

  Vehicle                vehicle_;
  FormationMpc           mpc_;
  FormationMpc::Solution solution_;    ///< the last, sound or not
  FormationMpc::Knots    flown_;       ///< of the last sound one
  std::optional<double>  start_;       ///< of flown_
  double                 guess_{0.0};  ///< the time of the first knot that the solver holds
};

}  // namespace slung_load
