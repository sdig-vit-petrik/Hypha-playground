#pragma once

/// @file
/// TickGatherer: puts the samples of four aircraft and of the load, which come one by one, together to what was measured at one time.

#include "slung_load/joint_filter.h"

#include <deque>
#include <limits>
#include <optional>

namespace slung_load {

class TickGatherer
{
public:
  static constexpr double kWait = 0.004;  // s, for what is missing of a tick

  /// The tick of that time, to put a sample in; nothing for one that comes after its tick was given out.
  Tick* at(double time);
  /// The oldest one, once all that is measured every 2 ms is in it or @p now is kWait later. The slow ones have to come before the last of the fast ones, or they are lost.
  std::optional<Tick> next(double now);

private:
  std::deque<Tick> ticks_;  ///< in the order of time
  double           given_{-std::numeric_limits<double>::infinity()};
};

}  // namespace slung_load
