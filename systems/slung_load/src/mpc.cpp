#include "slung_load/mpc.h"

#include <hypha/companions/node_state.h>

#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <chrono>

HYPHA_LOG_MODULE_INIT("formation_mpc")

namespace slung_load {

Mpc::Mpc() : vehicle_(Vehicle::load(hypha::config().path("vehicle_file"))), pilot_(vehicle_), orders_(vehicle_)
{
  for (int i = 1; i <= kUavs; ++i) {
    // 41 knots of four vectors, and the header
    trajectories.emplace_back(*this, "uav" + std::to_string(i) + "_trajectory", hypha::maxPayloadDynamic(8192));
  }
  this->setRate(hypha::Hz(1.0 / FormationMpc::kStep));
}

hypha::State Mpc::step(const hypha::CycleTime& time)
{
  const auto begin = std::chrono::steady_clock::now();
  if (!formation.usable()) {
    return hypha::companions::stateOf(formation, "formation");
  }
  if (maneuver.usable()) {
    orders_.hear(*maneuver, time.now.seconds(), fromMessage(formation->pose.position));
  }
  if (!orders_.plan()) {
    return hypha::waiting("no plan yet");
  }
  const double now = time.now.seconds(), stamp = std::min(now, seconds(formation->header.stamp));
  const auto   paths = pilot_.step(now, stamp, fromMessage(*formation), *orders_.plan(), orders_.start(), outsideOf(*formation));
  if (paths) {
    for (int i = 0; i < kUavs; ++i) {
      trajectories[i].send(toMessage((*paths)[i]));
    }
  } else {
    HYPHA_LOG_WARN("No solution (status {}): the aircraft go on along the last", pilot_.solution().status);
    return hypha::degraded("no solution: the aircraft go on along the last");
  }
  std_msgs::Float64 message;
  message.data = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
  step_ms.send(message);
  return hypha::ready();
}

}  // namespace slung_load
