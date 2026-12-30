#pragma once

/// @file
/// Room: the floor plan of where one may fly, with walls straight up from its outline.

#include "slung_load/load_shape.h"

#include <vector>

namespace slung_load {

class Room
{
public:
  /// @param outline  against the clock, seen from above
  explicit Room(std::vector<Eigen::Vector2d> outline) : outline_(std::move(outline)) {}
  /// Along x about y = 0.
  static Room passage(double width)
  {
    constexpr double kLong = 20.0;  // m, each way
    return Room({{-kLong, -width / 2}, {kLong, -width / 2}, {kLong, width / 2}, {-kLong, width / 2}});
  }
  /// Two passages that meet at a right angle: one comes along x from below, the other goes down along y. The inner edge of the corner is at the origin.
  static Room corner(double width)
  {
    constexpr double kLong = 20.0;
    return Room({{0, -kLong}, {width, -kLong}, {width, width}, {-kLong, width}, {-kLong, 0}, {0, 0}});
  }
  static Room square(double side) { return Room({{-side / 2, -side / 2}, {side / 2, -side / 2}, {side / 2, side / 2}, {-side / 2, side / 2}}); }

  /// m, to the nearest wall; below zero behind it.
  double gap(const Vec3& at) const { return -besideOutline(outline_, at.head<2>()); }

private:
  std::vector<Eigen::Vector2d> outline_;
};

}  // namespace slung_load
