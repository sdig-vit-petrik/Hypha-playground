#include "play_catch/planner.h"

#include <hypha_log/hypha_log.h>

#include <algorithm>

HYPHA_LOG_MODULE_INIT("catch_planner")

namespace play_catch {

namespace {

constexpr double kFarther = 1.0;   // s that a path goes on after the course has ended
constexpr double kLongest = 6.0;   // s

}  // namespace

Planner::Planner()
  : setup_(Setup::load(hypha::config().path("world_file"))), planner_(setup_, Tuning::load(hypha::config().path("flight_file")))
{
  for (int i = 1; i <= kAircraft; ++i) {
    const std::string aircraft = "aircraft" + std::to_string(i);
    odometry.emplace_back(*this, aircraft + "_odometry");
    // a knot every 20 ms, of four vectors, and the header
    paths.emplace_back(*this, aircraft + "_path", hypha::maxPayloadDynamic(64 * 1024));
  }
  this->setTrigger(ball);
}

void Planner::step(const hypha::CycleTime& time)
{
  if (ball.samples().empty() || !std::ranges::all_of(odometry, [](const auto& port) { return port.usable(); })) {
    return;
  }
  const auto tracked = fromMessage(ball.samples().back());
  Vec3       hooks = setup_.aircraft.uav_hook;
  for (const auto& port : odometry) {
    hooks += slung_load::fromMessage(port->pose.pose.position) / kAircraft;
  }
  if (!tracked || !hooks.allFinite()) {
    HYPHA_LOG_WARN("Refused a ball or an aircraft that is not finite");
    return;
  }

  const double now = time.now.seconds();
  planner_.step(now, tracked->ball, tracked->meet, hooks);
  const Course& course = planner_.course();
  const double  length = std::clamp(course.end() - now, 0.0, kLongest) + kFarther;
  for (int i = 0; i < kAircraft; ++i) {
    paths[i].send(slung_load::toMessage(pathOf(setup_, course, i, now, length)));
  }
  if (const auto where = planner_.lies()) {
    geometry_msgs::PointStamped message;
    message.header.stamp = time.stamp;
    message.header.frame_id = "world";
    slung_load::toMessage(*where, message.point);
    lies.send(message);
  }
  if (said_ != planner_.phase()) {
    said_ = planner_.phase();
    std_msgs::String message;
    message.data = nameOf(*said_);
    phase.send(message);
  }
}

}  // namespace play_catch
