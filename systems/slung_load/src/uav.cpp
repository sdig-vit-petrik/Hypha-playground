#include "slung_load/uav.h"

#include <hypha/companions/node_state.h>

#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <cmath>

HYPHA_LOG_MODULE_INIT("uav_controller")

namespace slung_load {

namespace {

UavGains readGains()
{
  const auto gain = [](const char* key) { return hypha::config("gains").required<double>(key, hypha::constraints::positive()); };
  return {gain("position"), gain("velocity"), gain("tilt"), gain("tilt_rate"), gain("heading"), gain("heading_rate")};
}

}  // namespace

Uav::Uav() : vehicle_(Vehicle::load(hypha::config().path("vehicle_file"))), controller_(vehicle_, readGains()), orders_(vehicle_),
             number_(static_cast<int>(hypha::config().required<int64_t>("aircraft", hypha::constraints::range(1, kUavs))) - 1)
{
  this->setTrigger(odometry);
}

hypha::State Uav::step(const hypha::CycleTime& time)
{
  if (trajectory.fresh()) {
    if (const auto path = fromMessage(*trajectory)) {
      controller_.follow(*path);
    } else {
      HYPHA_LOG_WARN("Refused a trajectory that is none");
    }
  }
  if (maneuver.fresh() && orders_.hear(*maneuver, time.now.seconds())) {
    controller_.own(ownPath(vehicle_, *orders_.plan(), orders_.start(), number_));
  }
  if (odometry.samples().empty()) {
    return hypha::companions::stateOf(odometry, "odometry");
  }
  const nav_msgs::Odometry& measured = odometry.samples().back();
  const UavState            state = fromMessage(measured);
  if (!state.position.allFinite() || !state.velocity.allFinite() || !state.attitude.coeffs().allFinite() || !state.rate.allFinite()) {
    HYPHA_LOG_WARN("Refused an odometry that is not finite");
    return hypha::degraded("the odometry is not finite");
  }
  const bool cell = tension.usable() && std::isfinite(tension->wrench.force.z);
  const auto pull = cell ? std::optional(tension->wrench.force.z) : std::nullopt;
  std::optional<Felt> felt;
  if (imu.usable() && counted.usable()) {
    felt = Felt{fromMessage(*imu).accelerometer, {}};
    std::ranges::copy(counted->speed, felt->rotor_speeds.begin());
  }
  const auto thrusts = controller_.step(seconds(measured.header.stamp), state, pull, felt);
  if (controller_.alone() != alone_) {
    alone_ = controller_.alone();
    HYPHA_LOG_WARN("{}", alone_ ? "No trajectories: flying the plan alone" : "Trajectories again");
  }
  if (!thrusts) {
    return hypha::waiting("no path yet");
  }
  slung_load_msgs::RotorSpeeds message;
  message.header.stamp = time.stamp;
  for (size_t r = 0; r < 4; ++r) {
    message.speed[r] = vehicle_.speedOf((*thrusts)[r]);
  }
  rotor_speeds.send(message);
  return alone_ ? hypha::degraded("no trajectories: flying the plan alone") : hypha::ready();
}

}  // namespace slung_load
