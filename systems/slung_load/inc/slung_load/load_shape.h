#pragma once

/// @file
/// LoadShape: what a large load looks like: an outline seen from above, as thick everywhere, and legs below it. A box is an outline with four corners. One
/// description for all who ask: the air for its faces, a cable for its distance, walls for how much room it takes.

#include "slung_load/state.h"

#include <string>
#include <vector>

namespace slung_load {

/// From a point to an outline in the plane; below zero inside.
double besideOutline(const std::vector<Eigen::Vector2d>& outline, const Eigen::Vector2d& point);

class LoadShape
{
public:
  struct Leg
  {
    Vec3   from, to;  ///< the foot is `to`
    double radius;
  };
  struct Patch
  {
    Vec3   at, normal;
    double area;
  };

  LoadShape() = default;
  /// @param outline  against the clock, seen from above
  /// @throws std::invalid_argument for one that is not, or a body without thickness.
  LoadShape(std::vector<Eigen::Vector2d> outline, double low, double high, std::vector<Leg> legs = {});
  static LoadShape box(const Vec3& size);
  /// [load] of a vehicle file: `size`, or [load.shape] with outline, low, high and legs. In the frame of the load, as Vehicle has it.
  /// @throws hypha::ConfigError for a file that has neither, or a shape that is none.
  static LoadShape load(const std::string& path);

  bool empty() const { return outline_.empty(); }
  /// m, from the surface; below zero inside. Between body and leg it may be a little too small.
  double distance(const Vec3& point) const;
  /// The same, but no more than @p most: quick for a point that is far away.
  double near(const Vec3& point, double most) const;
  /// Faces of some 0.25 m.
  std::vector<Patch> patches() const;
  /// What sticks out farthest: the corners of the body and the feet.
  const std::vector<Vec3>& corners() const { return corners_; }
  /// Along an axis of the world, from the least to the most, when it lies in this attitude.
  Eigen::Vector2d reach(const Eigen::Quaterniond& attitude, const Vec3& axis) const;

  /// Its outline seen from above, against the clock, with the hollows filled.
  std::vector<Eigen::Vector2d> shadow(const Vec3& position, const Eigen::Quaterniond& attitude) const;

  const std::vector<Eigen::Vector2d>& outline() const { return outline_; }
  const std::vector<Leg>&             legs() const { return legs_; }

private:
  std::vector<Eigen::Vector2d> outline_;
  double                       low_{0}, high_{0};
  std::vector<Leg>             legs_;
  std::vector<Vec3>            corners_;
  Vec3                         least_{Vec3::Zero()}, most_{Vec3::Zero()};  ///< of a box round it all
};

}  // namespace slung_load
