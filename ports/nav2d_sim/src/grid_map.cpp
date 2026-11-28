#include "nav2d_sim/grid_map.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace nav2d_sim {

namespace {

/// The yaw of a quaternion: a map's origin is a pose on the plane.
double yawOf(const geometry_msgs::Quaternion& q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

}  // namespace

GridMap::GridMap(const nav_msgs::OccupancyGrid& grid, int occupied_threshold)
  : resolution_(grid.info.resolution),
    width_(grid.info.width),
    height_(grid.info.height),
    origin_x_(grid.info.origin.position.x),
    origin_y_(grid.info.origin.position.y),
    origin_yaw_(yawOf(grid.info.origin.orientation)),
    cos_yaw_(std::cos(origin_yaw_)),
    sin_yaw_(std::sin(origin_yaw_))
{
  if (!(resolution_ > 0.0) || !std::isfinite(resolution_)) {
    throw std::invalid_argument("nav2d_sim: the resolution of the map is not positive");
  }
  if (occupied_threshold < 1 || occupied_threshold > 100) {
    throw std::invalid_argument("nav2d_sim: the occupied threshold is not in 1 to 100");
  }
  if (!std::isfinite(origin_x_) || !std::isfinite(origin_y_) || !std::isfinite(origin_yaw_)) {
    throw std::invalid_argument("nav2d_sim: the origin of the map is not finite");
  }
  if (grid.data.size() != static_cast<size_t>(width_) * static_cast<size_t>(height_)) {
    throw std::invalid_argument(
      "nav2d_sim: the map has " + std::to_string(grid.data.size()) + " cells, not "
      + std::to_string(width_) + " x " + std::to_string(height_));
  }
  occupied_.reserve(grid.data.size());
  for (const int8_t value : grid.data) {
    occupied_.push_back(value >= occupied_threshold);
  }
}

bool GridMap::occupied(int64_t ix, int64_t iy) const
{
  if (ix < 0 || iy < 0 || ix >= width_ || iy >= height_) {
    return true;
  }
  return occupied_[static_cast<size_t>(iy * width_ + ix)];
}

GridMap::Cell GridMap::toGrid(double x, double y) const
{
  const double dx = x - origin_x_;
  const double dy = y - origin_y_;
  return {
    (cos_yaw_ * dx + sin_yaw_ * dy) / resolution_, (-sin_yaw_ * dx + cos_yaw_ * dy) / resolution_};
}

// Amanatides and Woo, "A Fast Voxel Traversal Algorithm for Ray Tracing" (1987), in the cells of
// the grid: t is the distance in cells, and the beam enters a cell at the t of the boundary it
// crossed.
std::optional<double> GridMap::raycast(double x, double y, double angle, double max_range) const
{
  const Cell    start = toGrid(x, y);
  const double  grid_angle = angle - origin_yaw_;
  const double  dir_x = std::cos(grid_angle);
  const double  dir_y = std::sin(grid_angle);
  const double  limit = max_range / resolution_;
  const double  inf = std::numeric_limits<double>::infinity();

  if (!std::isfinite(start.x) || !std::isfinite(start.y) || start.x < 0.0 || start.y < 0.0
      || start.x >= static_cast<double>(width_) || start.y >= static_cast<double>(height_)) {
    return std::nullopt;
  }
  int64_t ix = static_cast<int64_t>(std::floor(start.x));
  int64_t iy = static_cast<int64_t>(std::floor(start.y));
  if (occupied(ix, iy)) {
    return 0.0;
  }

  const int64_t step_x = dir_x > 0.0 ? 1 : -1;
  const int64_t step_y = dir_y > 0.0 ? 1 : -1;
  // t of the next vertical and horizontal boundary, and the t between two of them
  double t_max_x = dir_x == 0.0
                     ? inf
                     : ((dir_x > 0.0 ? static_cast<double>(ix + 1) : static_cast<double>(ix))
                        - start.x)
                         / dir_x;
  double t_max_y = dir_y == 0.0
                     ? inf
                     : ((dir_y > 0.0 ? static_cast<double>(iy + 1) : static_cast<double>(iy))
                        - start.y)
                         / dir_y;
  const double t_delta_x = dir_x == 0.0 ? inf : 1.0 / std::abs(dir_x);
  const double t_delta_y = dir_y == 0.0 ? inf : 1.0 / std::abs(dir_y);

  for (;;) {
    double t = 0.0;
    if (t_max_x < t_max_y) {
      t = t_max_x;
      t_max_x += t_delta_x;
      ix += step_x;
    } else {
      t = t_max_y;
      t_max_y += t_delta_y;
      iy += step_y;
    }
    if (t > limit) {
      return std::nullopt;
    }
    if (ix < 0 || iy < 0 || ix >= width_ || iy >= height_) {
      return std::nullopt;  // left the map: nothing is known beyond it
    }
    if (occupied(ix, iy)) {
      return t * resolution_;
    }
  }
}

bool GridMap::collides(double x, double y, double radius) const
{
  const Cell    center = toGrid(x, y);
  const double  r = radius / resolution_;
  if (!std::isfinite(center.x) || !std::isfinite(center.y)) {
    return true;
  }
  const int64_t first_x = static_cast<int64_t>(std::floor(center.x - r));
  const int64_t last_x = static_cast<int64_t>(std::floor(center.x + r));
  const int64_t first_y = static_cast<int64_t>(std::floor(center.y - r));
  const int64_t last_y = static_cast<int64_t>(std::floor(center.y + r));
  for (int64_t iy = first_y; iy <= last_y; ++iy) {
    for (int64_t ix = first_x; ix <= last_x; ++ix) {
      // the point of the cell's square nearest to the center of the disk
      const double nearest_x = std::clamp(center.x, static_cast<double>(ix), static_cast<double>(ix + 1));
      const double nearest_y = std::clamp(center.y, static_cast<double>(iy), static_cast<double>(iy + 1));
      const double dx = center.x - nearest_x;
      const double dy = center.y - nearest_y;
      if (dx * dx + dy * dy <= r * r && occupied(ix, iy)) {
        return true;
      }
    }
  }
  return false;
}

}  // namespace nav2d_sim
