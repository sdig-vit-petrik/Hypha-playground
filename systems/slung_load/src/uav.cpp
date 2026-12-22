#include "slung_load/uav.h"

#include <hypha_log/hypha_log.h>

HYPHA_LOG_MODULE_INIT("uav_controller")

namespace slung_load {

namespace {

UavGains readGains()
{
  const auto gain = [](const char* key) { return hypha::config("gains").required<double>(key, hypha::constraints::positive()); };
  return {gain("position"), gain("velocity"), gain("tilt"), gain("tilt_rate"), gain("heading"), gain("heading_rate")};
}

}  // namespace

Uav::Uav() : vehicle_(Vehicle::load(hypha::config().path("vehicle_file"))), controller_(vehicle_, readGains())
{
  this->setTrigger(odometry);
}

void Uav::step(const hypha::CycleTime& time)
{
  if (trajectory.fresh()) {
    if (const auto path = fromMessage(*trajectory)) {
      controller_.follow(*path);
    } else {
      HYPHA_LOG_WARN("Refused a trajectory that is none");
    }
  }
  if (odometry.samples().empty()) {
    return;
  }
  const nav_msgs::Odometry& measured = odometry.samples().back();
  const auto   pull = tension.usable() ? std::optional(tension->wrench.force.z) : std::nullopt;
  const auto   thrusts = controller_.step(seconds(measured.header.stamp), fromMessage(measured), pull);
  if (!thrusts) {
    return;
  }
  slung_load_msgs::RotorSpeeds message;
  message.header.stamp = time.stamp;
  for (size_t r = 0; r < 4; ++r) {
    message.speed[r] = vehicle_.speedOf((*thrusts)[r]);
  }
  rotor_speeds.send(message);
}

}  // namespace slung_load
