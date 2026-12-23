#include "slung_load/sim.h"

#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>

HYPHA_LOG_MODULE_INIT("slung_load_sim")

namespace slung_load {

namespace {

namespace constraints = hypha::constraints;

constexpr uint64_t kFastEvery = 2, kSlowEvery = 20, kFormationEvery = 5;  // steps

std::optional<Spell> readSpell(const char* name, const char* what)
{
  const hypha::ConfigView table = hypha::config(name);
  const auto              value = table.optionalArray<double, 3>(what);
  if (!value) {
    return std::nullopt;
  }
  const double from = table.required<double>("from_s", constraints::nonNegative());
  return Spell{from, from + table.required<double>("for_s", constraints::positive()), Vec3((*value)[0], (*value)[1], (*value)[2])};
}

std::optional<Lie> readLie()
{
  const hypha::ConfigView table = hypha::config("effects.cell");
  const auto              factor = table.optional<double>("factor", constraints::finite());
  if (!factor) {
    return std::nullopt;
  }
  const double from = table.required<double>("from_s", constraints::nonNegative());
  return Lie{from, from + table.required<double>("for_s", constraints::positive()), *factor,
             table.required<double>("offset_newtons", constraints::finite())};
}

Plant makePlant(const Vehicle& vehicle, const Effects& effects)
{
  try {
    return Plant(vehicle, hypha::config().path("model_file"), effects);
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

Effects readEffects()
{
  const hypha::ConfigView table = hypha::config("effects");
  const auto              on = [&](const char* name) { return table.required<bool>(name); };
  Effects                 effects{.rotor_lag = on("rotor_lag"), .drag = on("drag"), .noise = on("noise"), .mismatch = on("mismatch"),
                                  .wind = on("wind"), .seed = table.required<uint32_t>("seed")};
  effects.wind_mean = table.required<double>("wind_mean", constraints::nonNegative());
  effects.wind_turbulence = table.required<double>("wind_turbulence", constraints::nonNegative());
  effects.push = readSpell("effects.push", "newtons");
  effects.gust = readSpell("effects.gust", "meters_per_s");
  effects.knock = readSpell("effects.knock", "newtons");
  effects.cell = readLie();
  return effects;
}

SlungLoadSim::SlungLoadSim()
  : vehicle_(Vehicle::load(hypha::config().path("vehicle_file"))),
    effects_(readEffects()),
    plant_(makePlant(vehicle_, effects_)),
    sensors_(plant_, vehicle_, effects_)
{
  for (int i = 1; i <= kUavs; ++i) {
    const std::string uav = "uav" + std::to_string(i);
    rotors.emplace_back(*this, uav + "_rotors", hypha::advisory);
    imu.emplace_back(*this, uav + "_imu");
    tension.emplace_back(*this, uav + "_tension");
    counted.emplace_back(*this, uav + "_counted");
    fix.emplace_back(*this, uav + "_fix");
    odometry.emplace_back(*this, uav + "_odometry");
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

  for (int i = 0; i < kUavs; ++i) {
    least_ = std::min(least_, plant_.tension(i));
  }
  if (steps_ % kFormationEvery == 0) {
    slung_load_msgs::FormationState message = toMessage(plant_.formation(), {plant_.loadMass(), plant_.wind()});
    message.header.stamp = time.stamp;
    formation.send(message);
    std_msgs::Float64 least;
    least.data = least_;
    least_tension.send(least);
    least_ = std::numeric_limits<double>::infinity();
  }
  for (int i = 0; i < kUavs && steps_ % kFastEvery == 0; ++i) {
    nav_msgs::Odometry message = toMessage(plant_.uav(i));
    message.header.stamp = time.stamp;
    message.child_frame_id = "uav" + std::to_string(i + 1);
    odometry[i].send(message);
  }
  this->measure(time.stamp);
  ++steps_;
}

void SlungLoadSim::measure(const hypha_msgs::RosTime& stamp)
{
  const auto send = [&](auto& port, auto message) {
    message.header.stamp = stamp;
    port.send(message);
  };
  if (steps_ % kFastEvery != 0) {
    return;
  }
  const bool slow = steps_ % kSlowEvery == 0;
  // the slow ones first: whoever wakes for the IMU has them
  if (slow) {
    slung_load_msgs::Ranges message;
    for (int i = 0; i < kUavs; ++i) {
      message.range[i] = sensors_.range(i);
    }
    send(ranges, message);
  }
  for (int i = 0; i < kUavs; ++i) {
    if (slow) {
      send(fix[i], toMessage(sensors_.fix(i)));
    }
    geometry_msgs::WrenchStamped pull;
    pull.header.frame_id = "uav" + std::to_string(i + 1) + "_hook";
    pull.wrench.force.z = sensors_.tension(i);
    send(tension[i], pull);
    slung_load_msgs::RotorSpeeds speeds;
    std::ranges::copy(sensors_.rotorSpeeds(i), speeds.speed.begin());
    send(counted[i], speeds);
    send(imu[i], toMessage(sensors_.uavImu(i)));
  }
  send(load_imu, toMessage(sensors_.loadImu()));
}

}  // namespace slung_load
