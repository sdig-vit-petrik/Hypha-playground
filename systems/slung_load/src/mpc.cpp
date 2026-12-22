#include "slung_load/mpc.h"

#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <chrono>

HYPHA_LOG_MODULE_INIT("formation_mpc")

namespace slung_load {

Mpc::Mpc() : vehicle_(Vehicle::load(hypha::config().path("vehicle_file"))), pilot_(vehicle_), plans_(loadPlans())
{
  for (int i = 1; i <= kUavs; ++i) {
    // 41 knots of four vectors, and the header
    trajectories.emplace_back(*this, "uav" + std::to_string(i) + "_trajectory", hypha::maxPayloadDynamic(8192));
  }
  this->setRate(hypha::Hz(1.0 / FormationMpc::kStep));
}

void Mpc::choose(const slung_load_msgs::Maneuver& wanted)
{
  if (wanted.plan.empty()) {
    const Vec3 hover = fromMessage(wanted.hover);
    if (hover.allFinite()) {
      plan_ = Plan::hover(vehicle_, hover);
    }
  } else if (const auto known = plans_.find(wanted.plan); known != plans_.end()) {
    plan_ = known->second;
    plan_start_ = seconds(wanted.start);
  } else {
    HYPHA_LOG_ERROR("No plan has the name '{}': going on with the last", wanted.plan);
  }
}

void Mpc::step(const hypha::CycleTime& time)
{
  const auto begin = std::chrono::steady_clock::now();
  if (maneuver.fresh()) {
    this->choose(*maneuver);
  }
  if (!plan_ || !formation.usable()) {
    return;
  }
  const double now = time.now.seconds(), stamp = std::min(now, seconds(formation->header.stamp));
  const auto   paths = pilot_.step(now, stamp, fromMessage(*formation), *plan_, plan_start_, outsideOf(*formation));
  if (paths) {
    for (int i = 0; i < kUavs; ++i) {
      trajectories[i].send(toMessage((*paths)[i]));
    }
  } else {
    HYPHA_LOG_WARN("No solution (status {}): the aircraft go on along the last", pilot_.solution().status);
  }
  std_msgs::Float64 message;
  message.data = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
  step_ms.send(message);
}

}  // namespace slung_load
