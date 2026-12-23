#pragma once

/// @file
/// The types of the algorithms as messages, and back.

#include "slung_load/aircraft_messages.h"
#include "slung_load/plan.h"
#include "slung_load/trajectory.h"

#include <hypha/hypha.h>

#include "slung_load_msgs/FormationState.h"

#include <map>
#include <string>

namespace slung_load {

slung_load_msgs::FormationState toMessage(const State& state, const Outside& outside);
State                     fromMessage(const slung_load_msgs::FormationState& message);
Outside                   outsideOf(const slung_load_msgs::FormationState& message);

/// The plans of the parameter file: `[[plans]]`, each with a name and a file. @throws hypha::ConfigError
std::map<std::string, Plan> loadPlans();

}  // namespace slung_load
