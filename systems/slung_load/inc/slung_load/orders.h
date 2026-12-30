#pragma once

/// @file
/// Orders: what is flown, out of the maneuvers that are heard. The MPC and each aircraft have one, with the same plans.
///
/// The reference never jumps: a plan that has begun is flown to its end, and what would have the load somewhere else than it
/// is now is refused. So a mission that starts again in the middle of a loop does no harm.

#include "slung_load/messages.h"

#include "slung_load_msgs/Maneuver.h"

#include <map>
#include <optional>
#include <string>

namespace slung_load {

class Orders
{
public:
  static constexpr double kNever = 1e12;  // s: the start of a plan of which only the hover before it is flown

  /// The formation of a hover: cables at 29 degrees, or the one in which a plan begins or ends there. Then plan() and name() are that plan, and start() is kNever if it is
  /// to begin.
  enum class Hover
  {
    cone,
    as_planned
  };

  /// Reads the plans of the parameter file. @throws hypha::ConfigError
  explicit Orders(const Vehicle& vehicle, Hover hover = Hover::cone) : vehicle_(vehicle), hover_(hover), plans_(loadPlans())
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
  const std::string& name() const
  {
    return name_;
  }
  const std::map<std::string, Plan>& plans() const
  {
    return plans_;
  }

private:
  /// Changes the order for a hover to one for the plan that begins there. @return whether there is anything to do
  bool asPlanned(slung_load_msgs::Maneuver& order, double now) const;

  Vehicle                     vehicle_;
  Hover                       hover_;
  std::map<std::string, Plan> plans_;
  std::optional<Plan>         plan_;
  double                      start_{0.0};
  std::string                 name_;  ///< empty: a hover
  bool                        refused_{false};  ///< said so already
};

}  // namespace slung_load
