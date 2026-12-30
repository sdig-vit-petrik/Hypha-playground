#pragma once

/// @file
/// Room: the floor plan of where one may fly, with walls straight up from its outline.

#include "slung_load/load_shape.h"

#include <algorithm>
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

  /// The same of a body with this outline from above: an edge of the room may stick into its side.
  double gap(const std::vector<Eigen::Vector2d>& body) const
  {
    double least = 1e18;
    for (const Eigen::Vector2d& corner : body) {
      least = std::min(least, -besideOutline(outline_, corner));
    }
    for (const Eigen::Vector2d& edge : outline_) {
      least = std::min(least, besideOutline(body, edge));
    }
    return least;
  }
  const std::vector<Eigen::Vector2d>& outline() const { return outline_; }

  /// m, from a place to the nearest point of each wall; two that meet in an edge which sticks out count once there.
  std::vector<Eigen::Vector2d> toWalls(const Vec3& at) const
  {
    std::vector<Eigen::Vector2d> all;
    for (size_t i = 0; i < outline_.size(); ++i) {
      const Eigen::Vector2d a = outline_[i], side = outline_[(i + 1) % outline_.size()] - a;
      const double          part = std::max((at.head<2>() - a).dot(side) / side.squaredNorm(), 0.0);
      if (part < 1) {
        all.emplace_back(a + part * side - at.head<2>());
      }
    }
    return all;
  }

private:
  std::vector<Eigen::Vector2d> outline_;
};

}  // namespace slung_load
