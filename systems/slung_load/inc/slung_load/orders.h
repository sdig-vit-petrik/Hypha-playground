#pragma once

/// @file
/// Orders: what is flown, out of the maneuvers that are heard. The MPC and each aircraft have one, with the same plans.
///
/// The reference never jumps: a plan that has begun is flown to its end, and what would have the load somewhere else than it
/// is now is refused. So a mission that starts again in the middle of a loop does no harm.

#include "slung_load/messages.h"

#include "slung_load_msgs/Maneuver.h"

#include <optional>

namespace slung_load {

class Orders
{
public:
  /// Reads the plans of the parameter file. @throws hypha::ConfigError
  explicit Orders(const Vehicle& vehicle) : vehicle_(vehicle), plans_(loadPlans())
  {
  }
  /// The first counts also in the middle of a plan, if it has the load where it is: @p load, for who knows that. @return whether something else is flown now
  bool hear(const slung_load_msgs::Maneuver& order, double now, const std::optional<Vec3>& load = std::nullopt);

  const std::optional<Plan>& plan() const
  {
    return plan_;
  }
  double start() const
  {
    return start_;
  }

private:
  Vehicle                     vehicle_;
  std::map<std::string, Plan> plans_;
  std::optional<Plan>         plan_;
  double                      start_{0.0};
  std::string                 name_;  ///< empty: a hover
  bool                        refused_{false};  ///< said so already
};

}  // namespace slung_load
