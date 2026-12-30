#include "play_catch/planner.h"

#include <hypha/companions/node_state.h>

#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <optional>
#include <stdexcept>

HYPHA_LOG_MODULE_INIT("catch_planner")

namespace play_catch {

namespace {

constexpr double kFarther = 1.0;   // s that a path goes on after the course has ended
constexpr double kLongest = 6.0;   // s

std::variant<CatchPlanner, FlowPlanner> makePlanner(const Setup& setup)
{
  if (!hypha::config().optional<std::string>("network_file")) {
    return CatchPlanner(setup, Tuning::load(hypha::config().path("flight_file")));
  }
  const std::string file = hypha::config().path("network_file");
  try {
    return FlowPlanner(setup, FlowTuning::load(hypha::config().path("flow_file")), Network::load(file));
  } catch (const std::logic_error& error) {
    throw hypha::ConfigError(file + ": " + error.what());
  } catch (const std::runtime_error& error) {
    throw hypha::ConfigError(error.what());
  }
}

}  // namespace

Planner::Planner() : setup_(Setup::load(hypha::config().path("world_file"))), planner_(makePlanner(setup_))
{
  for (int i = 1; i <= kAircraft; ++i) {
    const std::string aircraft = "aircraft" + std::to_string(i);
    odometry.emplace_back(*this, aircraft + "_odometry");
    // a knot every 20 ms, of four vectors, and the header
    paths.emplace_back(*this, aircraft + "_path", hypha::maxPayloadDynamic(64 * 1024));
  }
  this->setTrigger(ball);
}

hypha::State Planner::step(const hypha::CycleTime& time)
{
  for (const auto& port : odometry) {
    if (!port.usable()) {
      return hypha::companions::stateOf(port, "odometry of an aircraft");
    }
  }
  if (ball.samples().empty()) {
    return hypha::companions::stateOf(ball, "ball");
  }
  const auto                      tracked = fromMessage(ball.samples().back());
  std::array<UavState, kAircraft> aircraft;
  std::ranges::transform(odometry, aircraft.begin(), [](const auto& port) { return slung_load::fromMessage(*port); });
  if (!tracked || !std::ranges::all_of(aircraft, [](const UavState& state) { return state.position.allFinite() && state.velocity.allFinite(); })) {
    HYPHA_LOG_WARN("Refused a ball or an aircraft that is not finite");
    return hypha::degraded("the ball or an aircraft is not finite");
  }

  const double        now = time.now.seconds();
  std::optional<Vec3> where;
  if (auto* flow = std::get_if<FlowPlanner>(&planner_)) {
    flow->step({now, tracked->ball, tracked->meet, aircraft});
    this->say(flow->phase() == FlowPlanner::Phase::kWaiting ? "waiting" : "flowing");
  } else {
    CatchPlanner& planner = std::get<CatchPlanner>(planner_);
    Vec3          hooks = setup_.aircraft.uav_hook;
    std::ranges::for_each(aircraft, [&](const UavState& state) { hooks += state.position / kAircraft; });
    planner.step(now, tracked->ball, tracked->meet, hooks);
    where = planner.lies();
    this->say(nameOf(planner.phase()));
  }
  const Course& course = std::visit([](const auto& planner) -> const Course& { return planner.course(); }, planner_);
  const double  length = std::clamp(course.end() - now, 0.0, kLongest) + kFarther;
  for (int i = 0; i < kAircraft; ++i) {
    paths[i].send(slung_load::toMessage(pathOf(setup_, course, i, now, length)));
  }
  if (where) {
    geometry_msgs::PointStamped message;
    message.header.stamp = time.stamp;
    message.header.frame_id = "world";
    slung_load::toMessage(*where, message.point);
    lies.send(message);
  }
  return hypha::ready();
}

void Planner::say(const char* now)
{
  if (said_ != now) {
    said_ = now;
    std_msgs::String message;
    message.data = said_;
    phase.send(message);
  }
}

}  // namespace play_catch
