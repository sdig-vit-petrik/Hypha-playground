#pragma once

/// @file
/// The designs of WholeLaw for the flights of one process. WHOLE_CACHE=folder keeps them from one process to the next.

#include "slung_load/whole_design.h"

#include <cstdlib>
#include <utility>
#include <vector>

namespace slung_load::lab {

inline std::shared_ptr<const whole::Designs> designsFor(const Vehicle& vehicle, const Plan& plan)
{
  static std::vector<std::pair<State, std::shared_ptr<const whole::Designs>>> made;
  const State mark = plan.state(0) + plan.state(0.37 * plan.duration()) + State::Constant(plan.duration());
  for (const auto& [m, designs] : made) {
    if ((m - mark).norm() < 1e-9) {
      return designs;
    }
  }
  const char* folder = std::getenv("WHOLE_CACHE");
  made.emplace_back(mark, whole::makeDesigns(vehicle, plan, folder != nullptr ? folder : ""));
  return made.back().second;
}

}  // namespace slung_load::lab
