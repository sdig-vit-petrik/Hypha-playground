#include "play_catch/controller.h"

#include <hypha/companions/node_state.h>

#include <hypha_log/hypha_log.h>

#include <algorithm>

HYPHA_LOG_MODULE_INIT("aircraft_controller")

namespace play_catch {

Controller::Controller()
  : setup_(Setup::load(hypha::config().path("world_file"))), controller_(setup_, Gains::load(hypha::config().path("flight_file")))
{
  this->setTrigger(odometry);
}

hypha::State Controller::step(const hypha::CycleTime& time)
{
  if (path.fresh()) {
    if (const auto next = slung_load::fromMessage(*path)) {
      controller_.follow(*next);
    } else {
      HYPHA_LOG_WARN("Refused a path that is none");
    }
  }
  if (odometry.samples().empty()) {
    return hypha::companions::stateOf(odometry, "odometry");
  }
  const nav_msgs::Odometry& measured = odometry.samples().back();
  const UavState            state = slung_load::fromMessage(measured);
  if (!state.position.allFinite() || !state.velocity.allFinite() || !state.attitude.coeffs().allFinite() || !state.rate.allFinite()) {
    HYPHA_LOG_WARN("Refused an odometry that is not finite");
    return hypha::degraded("the odometry is not finite");
  }
  std::optional<Felt> felt;
  if (imu.usable() && counted.usable()) {
    felt = Felt{slung_load::fromMessage(*imu).accelerometer, {}};
    std::ranges::copy(counted->speed, felt->rotor_speeds.begin());
  }
  const auto thrusts = controller_.step(slung_load::seconds(measured.header.stamp), state, felt);
  if (!thrusts) {
    return hypha::waiting("no path yet");
  }
  slung_load_msgs::RotorSpeeds message;
  message.header.stamp = time.stamp;
  for (size_t r = 0; r < 4; ++r) {
    message.speed[r] = setup_.aircraft.speedOf((*thrusts)[r]);
  }
  rotor_speeds.send(message);
  return hypha::ready();
}

}  // namespace play_catch
