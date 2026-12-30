#pragma once

/// @file
/// Heights: how high the three aircraft are against each other. Each has its own fix, each fix wanders by some centimetres, and two that wander apart
/// tilt the net, and with it the throw, by a degree or two. Cameras tell: each aircraft sees the lights of the other two, and how far above its
/// horizon they are. How far they are from each other would not: a length between two that are as good as level says nothing about which is higher.

#include "play_catch/setup.h"

#include <array>

namespace play_catch {

/// How far above the horizon of aircraft i its camera sees aircraft j, rad: up[i][j].
struct Sights
{
  double                                               time;  ///< when the pictures were taken
  std::array<std::array<double, kAircraft>, kAircraft> up{};
};

class Heights
{
public:
  /// @p aircraft is what each says of itself at @p time.
  void see(double time, const std::array<UavState, kAircraft>& aircraft, const Sights& sights);
  /// How much too high each says that it is, m, against the mean of the three, which nobody can see.
  const std::array<double, kAircraft>& tooHigh() const
  {
    return too_high_;
  }

private:
  std::array<double, kAircraft> too_high_{};
  int                           seen_{0};
};

}  // namespace play_catch
