#pragma once

/// @file
/// Plan: what the formation is to do, a state every 0.05 s and between two of them a constant input.

#include "slung_load/state.h"
#include "slung_load/vehicle.h"

#include <string>
#include <vector>

namespace slung_load {

class Plan
{
public:
  /// A file of tools/slung_load/plan.py. @throws std::runtime_error for one that is not.
  static Plan load(const std::string& path);
  /// At rest there for ever, level, each cable leaning outwards by 29 degrees: how every plan starts and ends.
  static Plan hover(const Vehicle& vehicle, const Vec3& load);
  /// At rest there for ever as @p state has it.
  static Plan still(const State& state, double duration = 1.0);

  double duration() const
  {
    return step_ * static_cast<double>(x_.size() - 1);
  }
  /// @p time from the start of the plan; before it and past the end, the hover there.
  State state(double time) const;
  Input input(double time) const;

private:
  double             step_{1.0};
  std::vector<State> x_;
  std::vector<Input> u_;  ///< one for each step
};

}  // namespace slung_load
