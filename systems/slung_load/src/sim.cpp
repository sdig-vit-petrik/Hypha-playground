#include "slung_load/sim.h"

#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>

HYPHA_LOG_MODULE_INIT("slung_load_sim")

namespace slung_load {

namespace {

namespace constraints = hypha::constraints;

constexpr uint64_t kOdometryEvery = 2, kFormationEvery = 5;  // steps

Plant makePlant(const Vehicle& vehicle)
{
  try {
    return Plant(vehicle, hypha::config().path("model_file"));
  } catch (const std::runtime_error& error) {
    throw hypha::ConfigError(error.what());
  }
}

/// HYPHA_OPEN_LOOP=1: this node waits for no other.
bool openLoop()
{
  const char* value = std::getenv("HYPHA_OPEN_LOOP");
  return value != nullptr && std::string(value) == "1";
}

}  // namespace

SlungLoadSim::SlungLoadSim() : vehicle_(Vehicle::load(hypha::config().path("vehicle_file"))), plant_(makePlant(vehicle_))
{
  for (int i = 1; i <= kUavs; ++i) {
    const std::string uav = "uav" + std::to_string(i);
    rotors.emplace_back(*this, uav + "_rotors", hypha::advisory);
    odometry.emplace_back(*this, uav + "_odometry");
    tension.emplace_back(*this, uav + "_tension");
  }
  const auto start = hypha::config().requiredArray<double, 3>("load_start");
  plant_.reset(Plan::hover(vehicle_, {start[0], start[1], start[2]}).state(0));

  const hypha::ConfigView   clock = hypha::config("clock");
  hypha::ClockDriverOptions driver;
  driver.start = hypha::Time::fromSeconds(clock.required<double>("start_s", constraints::finite()));
  driver.timeout = hypha::Duration::fromSeconds(clock.required<double>("timeout_s", constraints::positive()));
  driver.realTimeFactor = clock.optional<double>("real_time_factor", constraints::positive());
  for (const hypha::ConfigView entry : clock.list("participants")) {
    const auto name = entry.required<std::string>("", constraints::nonempty());
    if (!openLoop()) {
      driver.participants.push_back(name);
    }
  }
  this->setRate(hypha::Hz(1.0 / Plant::kStep));
  this->setClockDriver(driver);
}

void SlungLoadSim::step(const hypha::CycleTime& time)
{
  if (!airborne_ && std::ranges::all_of(rotors, [](const auto& port) { return port.usable(); })) {
    airborne_ = true;
    HYPHA_LOG_INFO("All four aircraft fly: the load is theirs");
    std_msgs::Bool message;
    message.data = true;
    airborne.send(message);
  }
  if (airborne_) {
    std::array<Rotors, kUavs> thrusts{};
    for (int i = 0; i < kUavs; ++i) {
      for (size_t r = 0; r < 4 && rotors[i].usable(); ++r) {
        const double speed = rotors[i]->speed[r];
        thrusts[i][r] = std::isfinite(speed) ? vehicle_.thrustOf(std::clamp(speed, 0.0, vehicle_.rotor_speed_max)) : 0.0;
      }
    }
    plant_.step(thrusts);
  }

  if (steps_ % kFormationEvery == 0) {
    slung_load_msgs::FormationState message = toMessage(plant_.formation());
    message.header.stamp = time.stamp;
    formation.send(message);
  }
  for (int i = 0; i < kUavs && steps_ % kOdometryEvery == 0; ++i) {
    geometry_msgs::WrenchStamped pull;
    pull.header.stamp = time.stamp;
    pull.header.frame_id = "uav" + std::to_string(i + 1) + "_hook";
    pull.wrench.force.z = plant_.tension(i);
    tension[i].send(pull);
    nav_msgs::Odometry message = toMessage(plant_.uav(i));
    message.header.stamp = time.stamp;
    message.child_frame_id = "uav" + std::to_string(i + 1);
    odometry[i].send(message);
  }
  ++steps_;
}

}  // namespace slung_load
