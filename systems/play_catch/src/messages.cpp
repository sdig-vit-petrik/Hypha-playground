#include "play_catch/messages.h"

#include <algorithm>
#include <cmath>

namespace play_catch {

play_catch_msgs::Sights toMessage(const Sights& sights)
{
  play_catch_msgs::Sights message;
  message.header.stamp = hypha::toRosTime(hypha::Time::fromSeconds(sights.time));
  for (int i = 0; i < kAircraft; ++i) {
    std::ranges::copy(sights.up[i], message.up.begin() + i * kAircraft);
  }
  return message;
}

Sights fromMessage(const play_catch_msgs::Sights& message)
{
  Sights sights{slung_load::seconds(message.header.stamp), {}};
  for (int i = 0; i < kAircraft; ++i) {
    std::copy_n(message.up.begin() + i * kAircraft, kAircraft, sights.up[i].begin());
  }
  return sights;
}

play_catch_msgs::BallState toMessage(const BallState& ball, const std::optional<Crossing>& meet)
{
  play_catch_msgs::BallState message;
  message.header.stamp = hypha::toRosTime(hypha::Time::fromSeconds(ball.time));
  message.header.frame_id = "world";
  message.flying = ball.flying;
  message.flights = ball.flights;
  slung_load::toMessage(ball.ball.position, message.position);
  slung_load::toMessage(ball.ball.velocity, message.velocity);
  message.deviation = ball.deviation;
  message.drag = ball.drag;
  message.meets = meet.has_value();
  if (meet) {
    message.meet_time = hypha::toRosTime(hypha::Time::fromSeconds(meet->time));
    message.meet_place = {meet->place.x(), meet->place.y()};
    message.meet_covariance = {meet->covariance(0, 0), meet->covariance(1, 0), meet->covariance(1, 1)};
  }
  return message;
}

std::optional<TrackedBall> fromMessage(const play_catch_msgs::BallState& message)
{
  TrackedBall out;
  out.ball.flying = message.flying;
  out.ball.flights = message.flights;
  out.ball.time = slung_load::seconds(message.header.stamp);
  out.ball.ball = {slung_load::fromMessage(message.position), slung_load::fromMessage(message.velocity)};
  out.ball.deviation = message.deviation;
  out.ball.drag = message.drag;
  if (!out.ball.ball.position.allFinite() || !out.ball.ball.velocity.allFinite() || !std::isfinite(message.deviation) || !std::isfinite(message.drag)) {
    return std::nullopt;
  }
  if (message.meets) {
    const auto& c = message.meet_covariance;
    out.meet = Crossing{slung_load::seconds(message.meet_time), {message.meet_place[0], message.meet_place[1]},
                        Eigen::Matrix2d{{c[0], c[1]}, {c[1], c[2]}}};
    if (!out.meet->place.allFinite() || !out.meet->covariance.allFinite()) {
      return std::nullopt;
    }
  }
  return out;
}

play_catch_msgs::Net toMessage(const std::vector<Vec3>& net, int edges)
{
  play_catch_msgs::Net message;
  message.header.frame_id = "world";
  message.edges = edges;
  for (const Vec3& point : net) {
    slung_load::toMessage(point, message.points.emplace_back());
  }
  return message;
}

}  // namespace play_catch
