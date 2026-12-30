#pragma once

/// @file
/// slung_load_view: what Foxglove needs to draw the formation, from the truth of the simulator. Nothing flies by it.
///
///   in   /truth/formation         slung_load_msgs/FormationState: the load and the cables
///   in   /truth/uav<i>/odometry   nav_msgs/Odometry, i = 1..4: the centre of mass, its attitude
///   out  /tf                      world -> load, uav<i>, cable<i>, each as soon as what it needs has arrived
///   out  /robot_description       std_msgs/String, latched: model/formation.urdf
///   out  /load/trail              nav_msgs/Path: where the load has been
///   out  /load/plan               nav_msgs/Path, latched: where the plan takes the load

#include "slung_load/vehicle.h"

#include <hypha/hypha.h>

#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <slung_load_msgs/FormationState.h>
#include <std_msgs/String.h>
#include <tf2_msgs/TFMessage.h>

#include <cstdint>
#include <deque>

namespace slung_load {

class SlungLoadView final : public hypha::CycleNode
{
public:
  static constexpr double kRate = 30.0;  // Hz

  /// Reads the parameters of the node. @throws hypha::ConfigError, std::runtime_error for a file that is not sound.
  SlungLoadView();

  Latest<slung_load_msgs::FormationState> formation{*this, "formation"};
  Latest<nav_msgs::Odometry>              uav1{*this, "uav1"};
  Latest<nav_msgs::Odometry>              uav2{*this, "uav2"};
  Latest<nav_msgs::Odometry>              uav3{*this, "uav3"};
  Latest<nav_msgs::Odometry>              uav4{*this, "uav4"};

  Output<tf2_msgs::TFMessage> tf{*this, "tf", maxPayloadDynamic(8 * 1024)};
  Output<std_msgs::String>    robot_description{*this, "robot_description", latched, maxPayloadDynamic(64 * 1024)};
  Output<nav_msgs::Path>      trail{*this, "trail", maxPayloadDynamic(128 * 1024)};
  Output<nav_msgs::Path>      plan{*this, "plan", latched, maxPayloadDynamic(128 * 1024)};

  hypha::State step(const hypha::CycleTime& time) override;

private:
  void sendTransforms(const hypha::CycleTime& time);
  void sendTrail(const hypha::CycleTime& time);

  Vec3             uav_hook_;
  int64_t          trail_length_;   // ns
  int64_t          trail_period_;   // ns, between two sends
  size_t           trail_points_;   // the bound, whatever the stamps do
  std_msgs::String description_;
  nav_msgs::Path   plan_path_;

  std::deque<geometry_msgs::PoseStamped> poses_;
  int64_t                                next_trail_{0};
  bool                                   trail_changed_{false};
  bool                                   sent_once_{false};
};

}  // namespace slung_load
