#pragma once

/// @file
/// CellWatch: whether the load cell of an aircraft can be believed. What pulls on an aircraft is also its mass times what its
/// accelerometer says, less the thrust that its rotors have at the speeds they turn: of a cell that lies the two differ.

#include "slung_load/uav_controller.h"

#include <optional>

namespace slung_load {

class CellWatch
{
public:
  explicit CellWatch(const Vehicle& vehicle) : vehicle_(vehicle) {}

  /// One sample of the cell, with what is felt at the same time, at the speed @p speed. A cell that has lied is believed
  /// again after half a second in which it agrees. In the first second with thrust every cell is believed: how strong the
  /// rotors are is not known yet. Something that pushes the aircraft itself looks like a lie while it lasts, and so do
  /// rotors that grow weaker in flight, for good: which of the two is broken cannot be seen from here.
  bool believes(double time, double newtons, const Felt& felt, double speed);

private:
  Vehicle               vehicle_;
  std::optional<double> time_;
  double                factor_{1.0};  ///< what the rotors give, against the file: learnt from the cell while it is believed,
  double                learnt_{0.0};  ///< for this long, s
  double                off_{0.0};     ///< N, smoothed
  double                agrees_{0.0};  ///< s, for which it has
  bool                  lies_{false};
};

}  // namespace slung_load
