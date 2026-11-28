#pragma once

/// @file
/// GridMap: the cells of a nav_msgs/OccupancyGrid, for what the simulator needs of a map: the
/// distance a laser beam travels before it hits an occupied cell, and whether the robot's disk
/// touches one. Pure geometry, no node and no bus.

#include <nav_msgs/OccupancyGrid.h>

#include <cstdint>
#include <optional>
#include <vector>

namespace nav2d_sim {

class GridMap
{
public:
  /// @param occupied_threshold a cell is an obstacle when its value is at least this
  ///        (nav_msgs: 0 free .. 100 occupied, -1 unknown). Free and unknown cells are open: a
  ///        beam passes through them and the robot may stand on them.
  /// @throws std::invalid_argument for a resolution that is not positive and finite, or data
  ///         that is not width x height cells, or a threshold outside 1 to 100.
  GridMap(const nav_msgs::OccupancyGrid& grid, int occupied_threshold);

  /// A cell of the grid; the cells beyond its edge are obstacles, since the robot cannot leave
  /// the map.
  bool occupied(int64_t ix, int64_t iy) const;

  /// The distance from (@p x, @p y), in the frame of the map, along the direction @p angle to the
  /// edge of the first occupied cell: 0 when it starts in one. Empty when the beam reaches
  /// @p max_range or leaves the map first, or starts outside it.
  std::optional<double> raycast(double x, double y, double angle, double max_range) const;

  /// Whether the disk of @p radius at (@p x, @p y) touches an occupied cell or the edge of the map.
  bool collides(double x, double y, double radius) const;

  double  resolution() const
  {
    return resolution_;
  }
  int64_t width() const
  {
    return width_;
  }
  int64_t height() const
  {
    return height_;
  }

private:
  /// A point of the map frame, in cells of the grid (the origin's yaw undone).
  struct Cell
  {
    double x, y;
  };
  Cell toGrid(double x, double y) const;

  double                   resolution_;
  int64_t                  width_;
  int64_t                  height_;
  double                   origin_x_;
  double                   origin_y_;
  double                   origin_yaw_;
  double                   cos_yaw_;
  double                   sin_yaw_;
  std::vector<bool>        occupied_;  // row-major, x fastest, as nav_msgs
};

}  // namespace nav2d_sim
