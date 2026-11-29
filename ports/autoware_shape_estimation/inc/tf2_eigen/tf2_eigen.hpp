#pragma once

// hypha port: the part of tf2_eigen that the core uses: tf2::fromMsg of a pose into an Eigen::Affine3d, as the package writes it (the
// quaternion as it is, no normalisation). (UPSTREAM.md, "Stand-ins".)

#include <geometry_msgs/msg/pose.hpp>

#include <Eigen/Geometry>

namespace tf2
{

inline void fromMsg(const geometry_msgs::msg::Pose & msg, Eigen::Affine3d & out)
{
  out = Eigen::Affine3d(
    Eigen::Translation3d(msg.position.x, msg.position.y, msg.position.z) *
    Eigen::Quaterniond(msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z));
}

}  // namespace tf2
