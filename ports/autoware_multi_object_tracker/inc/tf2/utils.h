#pragma once

// hypha port: the part of tf2/utils.hpp that the core uses, tf2::getYaw of a quaternion message, and the LinearMath types
// (tf2::Vector3, tf2::Quaternion) that the header brings in with it. The body is `tf2::impl::getYaw(const tf2::Quaternion &)`
// of tf2/impl/utils.h (geometry2 8fef92a), unchanged (UPSTREAM.md, "Stand-ins").

#include <geometry_msgs/msg/quaternion.hpp>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

#include <cmath>

namespace tf2
{

inline double getYaw(const tf2::Quaternion & q)
{
  double yaw;

  double sqw;
  double sqx;
  double sqy;
  double sqz;

  sqx = q.x() * q.x();
  sqy = q.y() * q.y();
  sqz = q.z() * q.z();
  sqw = q.w() * q.w();

  // Cases derived from https://orbitalstation.wordpress.com/tag/quaternion/
  double sarg = -2 * (q.x()*q.z() - q.w()*q.y()) / (sqx + sqy + sqz + sqw); /* normalization added from urdfom_headers */

  if (sarg <= -0.99999) {
    yaw   = -2 * atan2(q.y(), q.x());
  } else if (sarg >= 0.99999) {
    yaw   = 2 * atan2(q.y(), q.x());
  } else {
    yaw   = atan2(2 * (q.x()*q.y() + q.w()*q.z()), sqw + sqx - sqy - sqz);
  }
  return yaw;
}

inline double getYaw(const geometry_msgs::msg::Quaternion & message)
{
  return getYaw(tf2::Quaternion(message.x, message.y, message.z, message.w));
}

}  // namespace tf2
