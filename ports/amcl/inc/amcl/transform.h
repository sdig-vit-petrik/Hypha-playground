#pragma once

/// @file
/// Transform: a rigid transform in 3-D, the part of `tf2::Transform` that amcl uses. The filter is
/// planar, so a pose is (x, y, yaw), but the transform of odom to base_link comes from TF whole,
/// and the map to odom transform that amcl publishes is made of it.

#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Transform.h>

#include <cmath>

namespace amcl {

struct Vec3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

/// A unit quaternion.
struct Quat
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double w{1.0};
};

class Transform
{
public:
  Transform() = default;
  Transform(const Vec3& origin, const Quat& rotation) : origin_(origin), rotation_(normalized(rotation))
  {
  }

  /// A pose on the plane: (x, y) and a rotation of @p yaw about z.
  static Transform fromPlanar(double x, double y, double yaw)
  {
    return Transform({x, y, 0.0}, {0.0, 0.0, std::sin(yaw / 2.0), std::cos(yaw / 2.0)});
  }

  static Transform fromMsg(const geometry_msgs::Transform& t)
  {
    return Transform({t.translation.x, t.translation.y, t.translation.z},
                     {t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w});
  }

  static Transform fromMsg(const geometry_msgs::Pose& p)
  {
    return Transform({p.position.x, p.position.y, p.position.z},
                     {p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w});
  }

  const Vec3& origin() const
  {
    return origin_;
  }
  const Quat& rotation() const
  {
    return rotation_;
  }

  /// The yaw of the rotation (`tf2::getYaw`).
  double yaw() const
  {
    return yawOf(rotation_);
  }

  static double yawOf(const Quat& q)
  {
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }

  /// This, then @p other: `this * other`, the pose of the frame @p other is in, in this one's parent.
  Transform operator*(const Transform& other) const
  {
    const Vec3 p = rotate(rotation_, other.origin_);
    return Transform(
      {origin_.x + p.x, origin_.y + p.y, origin_.z + p.z}, multiply(rotation_, other.rotation_));
  }

  Transform inverse() const
  {
    const Quat inv{-rotation_.x, -rotation_.y, -rotation_.z, rotation_.w};
    const Vec3 p = rotate(inv, origin_);
    return Transform({-p.x, -p.y, -p.z}, inv);
  }

  geometry_msgs::Transform toMsg() const
  {
    geometry_msgs::Transform t;
    t.translation.x = origin_.x;
    t.translation.y = origin_.y;
    t.translation.z = origin_.z;
    t.rotation.x = rotation_.x;
    t.rotation.y = rotation_.y;
    t.rotation.z = rotation_.z;
    t.rotation.w = rotation_.w;
    return t;
  }

private:
  static Quat normalized(const Quat& q)
  {
    const double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    return n > 0.0 ? Quat{q.x / n, q.y / n, q.z / n, q.w / n} : Quat{};
  }

  static Quat multiply(const Quat& a, const Quat& b)
  {
    return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
  }

  static Vec3 rotate(const Quat& q, const Vec3& v)
  {
    const Vec3 t{2.0 * (q.y * v.z - q.z * v.y), 2.0 * (q.z * v.x - q.x * v.z), 2.0 * (q.x * v.y - q.y * v.x)};
    return {v.x + q.w * t.x + (q.y * t.z - q.z * t.y), v.y + q.w * t.y + (q.z * t.x - q.x * t.z),
            v.z + q.w * t.z + (q.x * t.y - q.y * t.x)};
  }

  Vec3 origin_;
  Quat rotation_;
};

}  // namespace amcl
