#pragma once

// hypha port: the part of tf2_geometry_msgs that the core uses: tf2::toMsg of a quaternion, as the package writes it (the four
// components). (UPSTREAM.md, "Stand-ins".)

#include <geometry_msgs/msg/quaternion.hpp>

// the LinearMath types, which the real header brings in (through tf2/LinearMath/Transform.h)
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

namespace tf2
{

inline geometry_msgs::msg::Quaternion toMsg(const tf2::Quaternion & in)
{
  geometry_msgs::msg::Quaternion out;
  out.w = in.getW();
  out.x = in.getX();
  out.y = in.getY();
  out.z = in.getZ();
  return out;
}

}  // namespace tf2
