#pragma once

// The two functions of autoware_utils_geometry/geometry.hpp (autoware_utils 1.11.0) that the ground filter calls, as
// upstream writes them, for the points of the core (pcl::PointXYZ). The header itself pulls tf2, boost geometry and the
// planning messages, which are no part of a cloud filter. `geometry_msgs::build<Point>()` of ROS 2 is a plain
// aggregate here.

#include <geometry_msgs/msg/point.hpp>

#include <cmath>

namespace autoware_utils_geometry
{
template <class T>
geometry_msgs::msg::Point get_point(const T & p)
{
  geometry_msgs::msg::Point point;
  point.x = p.x;
  point.y = p.y;
  point.z = p.z;
  return point;
}

template <class Point1, class Point2>
double calc_distance3d(const Point1 & point1, const Point2 & point2)
{
  const auto p1 = get_point(point1);
  const auto p2 = get_point(point2);
  // To be replaced by std::hypot(dx, dy, dz) in C++17
  return std::hypot(std::hypot(p1.x - p2.x, p1.y - p2.y), p1.z - p2.z);
}
}  // namespace autoware_utils_geometry
