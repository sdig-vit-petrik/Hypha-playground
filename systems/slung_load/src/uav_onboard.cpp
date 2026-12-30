#include "slung_load/uav_onboard.h"

#include "slung_load/uav.h"

#include <hypha/companions/node_state.h>

#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <cmath>
#include <utility>

HYPHA_LOG_MODULE_INIT("uav_onboard")

namespace slung_load {

UavOnboard::UavOnboard() : UavOnboard(Vehicle::load(hypha::config().path("vehicle_file"))) {}

UavOnboard::UavOnboard(const Vehicle& vehicle)
  : UavEstimator(vehicle), vehicle_(vehicle), gains_(readGains()), orders_(vehicle, Orders::Hover::as_planned),
    number_(static_cast<int>(hypha::config().required<int64_t>("aircraft", hypha::constraints::range(1, kUavs))) - 1),
    alone_after_s_(hypha::config().required<double>("alone_after_s", hypha::constraints::positive()))
{
  this->setTrigger(command);
}

hypha::State UavOnboard::step(const hypha::CycleTime& time)
{
  const double now = time.now.seconds();
  for (const slung_load_msgs::RotorSpeeds& said : command.samples()) {
    if (std::ranges::all_of(said.speed, [](double speed) { return std::isfinite(speed); })) {
      told_ = now;
      rotor_speeds.send(said);
    }
  }
  if (imu.samples().empty()) {
    return hypha::companions::stateOf(imu, "IMU");
  }
  const hypha::State estimate = UavEstimator::step(time);
  if (maneuver.usable() && orders_.hear(*maneuver, now)) {
    controller_.emplace(vehicle_, gains_);
    controller_->follow(ownPath(vehicle_, *orders_.plan(), orders_.start(), number_));
  }
  const auto thrusts = this->alone(now);
  const bool alone = told_ && now > *told_ + alone_after_s_;
  if (alone != std::exchange(alone_, alone)) {
    HYPHA_LOG_WARN("{}", alone ? "No commands: flying the plan alone" : "Commands again");
  }
  if (!alone || !thrusts) {
    return estimate;
  }
  slung_load_msgs::RotorSpeeds message;
  message.header.stamp = time.stamp;
  for (size_t r = 0; r < 4; ++r) {
    message.speed[r] = vehicle_.speedOf((*thrusts)[r]);
  }
  rotor_speeds.send(message);
  return hypha::degraded("no commands: flying the plan alone");
}

std::optional<Rotors> UavOnboard::alone(double now)
{
  const auto state = this->filter().state();
  if (!controller_ || !state) {
    return std::nullopt;
  }
  const bool cell = this->believed() && tension.usable() && std::isfinite(tension->wrench.force.z);
  const auto pull = cell ? std::optional(tension->wrench.force.z) : std::nullopt;
  std::optional<Felt> felt;
  if (counted.usable()) {
    felt = Felt{fromMessage(imu.samples().back()).accelerometer, {}};
    std::ranges::copy(counted->speed, felt->rotor_speeds.begin());
  }
  return controller_->step(now, *state, pull, felt);
}

}  // namespace slung_load
