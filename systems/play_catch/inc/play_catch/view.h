#pragma once

/// @file
/// CatchView: what Foxglove needs to draw the game, from the truth of the simulator and from what the tracker believes. Nothing
/// flies by it.
///
///   in   aircraft1 ..       nav_msgs/Odometry
///   in   ball               nav_msgs/Odometry
///   in   net                play_catch_msgs/Net
///   in   tracked            play_catch_msgs/BallState, of the tracker
///   in   score              play_catch_msgs/Score
///   out  tf                 world -> aircraft1 .., ball, each as soon as it is known
///   out  robot_description  std_msgs/String, latched: model/play_catch.urdf
///   out  net_lines          nav_msgs/Path: along every thread and every string
///   out  trail              nav_msgs/Path: where the ball has been
///   out  prediction         nav_msgs/Path: where the tracker thinks it will fly, down to the net; empty when it does not fly there
///   out  scoreboard         std_msgs/String, latched

#include "play_catch/messages.h"

#include <nav_msgs/Path.h>
#include <std_msgs/String.h>
#include <tf2_msgs/TFMessage.h>

#include "play_catch_msgs/Score.h"

#include <deque>

namespace play_catch {

class CatchView final : public hypha::CycleNode
{
public:
  static constexpr double kRate = 30.0;  // Hz

  /// @throws hypha::ConfigError for a file or a value that is wrong
  CatchView();

  std::deque<hypha::Latest<nav_msgs::Odometry>> aircraft;
  hypha::Latest<nav_msgs::Odometry>             ball{*this, "ball"};
  hypha::Latest<play_catch_msgs::Net>           net{*this, "net"};
  hypha::Latest<play_catch_msgs::BallState>     tracked{*this, "tracked"};
  hypha::Arrivals<play_catch_msgs::Score>       score{*this, "score"};

  hypha::Output<tf2_msgs::TFMessage> tf{*this, "tf", hypha::maxPayloadDynamic(8 * 1024)};
  hypha::Output<std_msgs::String>    robot_description{*this, "robot_description", hypha::latched, hypha::maxPayloadDynamic(64 * 1024)};
  hypha::Output<nav_msgs::Path>      net_lines{*this, "net_lines", hypha::maxPayloadDynamic(64 * 1024)};
  hypha::Output<nav_msgs::Path>      trail{*this, "trail", hypha::maxPayloadDynamic(64 * 1024)};
  hypha::Output<nav_msgs::Path>      prediction{*this, "prediction", hypha::maxPayloadDynamic(16 * 1024)};
  hypha::Output<std_msgs::String>    scoreboard{*this, "scoreboard", hypha::latched};

  hypha::State step(const hypha::CycleTime& time) override;

private:
  void sendTransforms(const hypha::CycleTime& time);
  void sendNet(const hypha::CycleTime& time);
  void sendBall(const hypha::CycleTime& time);
  void count();

  Setup            setup_;
  std_msgs::String description_;
  std::deque<Vec3> trail_;
  int              throws_{0}, caught_{0}, returned_{0};
  bool             sent_once_{false};
};

/// The way of a pen that goes over every thread of a triangular grid with @p edges along a side, and over no other line: indices of
/// its points, row by row as Plant::net() has them. It comes to the corners 0, 1, 2 in this order.
std::vector<int> threads(int edges);

}  // namespace play_catch
