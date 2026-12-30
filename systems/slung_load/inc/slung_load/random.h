#pragma once

/// @file
/// Random: numbers that are the same for a seed on every platform, which those of <random>'s distributions are not.

#include "slung_load/state.h"

#include <cmath>
#include <numbers>
#include <random>

namespace slung_load {

class Random
{
public:
  explicit Random(unsigned seed) : engine_(seed) {}

  /// Between @p low and @p high.
  double uniform(double low, double high)
  {
    return low + (high - low) * (engine_() + 0.5) / 4294967296.0;
  }
  /// Of the normal distribution, with a deviation of 1.
  double normal()
  {
    const double size = std::sqrt(-2.0 * std::log(uniform(0, 1)));
    return size * std::cos(2.0 * std::numbers::pi * uniform(0, 1));
  }
  Vec3 normal3()
  {
    const double x = normal(), y = normal(), z = normal();
    return {x, y, z};
  }

private:
  std::mt19937 engine_;
};

}  // namespace slung_load
