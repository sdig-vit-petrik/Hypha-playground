#include "play_catch/catch_sim.h"

#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>

HYPHA_LOG_MODULE_INIT("catch_sim")

namespace play_catch {

namespace {

namespace constraints = hypha::constraints;

constexpr uint64_t kFastEvery = 1, kPushEvery = 5, kSlowEvery = 20, kShowEvery = 10, kNetEvery = 20;  // steps

Effects readEffects()
{
  const hypha::ConfigView table = hypha::config("effects");
  const auto              on = [&](const char* name) { return table.required<bool>(name); };
  return {.rotor_lag = on("rotor_lag"), .noise = on("noise"), .mismatch = on("mismatch"), .wind = on("wind"), .seed = table.required<uint32_t>("seed")};
}

/// HYPHA_OPEN_LOOP=1: this node waits for no other.
bool openLoop()
{
  const char* value = std::getenv("HYPHA_OPEN_LOOP");
  return value != nullptr && std::string(value) == "1";
}

}  // namespace

CatchSim::CatchSim() : CatchSim(Setup::load(worldFile()), readEffects()) {}

CatchSim::CatchSim(const Setup& setup, const Effects& effects)
  : setup_(setup), plant_(setup, effects), sensors_(plant_, setup, effects), kid_(setup, effects.seed)
{
  for (int i = 1; i <= kAircraft; ++i) {
    const std::string aircraft = "aircraft" + std::to_string(i);
    rotors.emplace_back(*this, aircraft + "_rotors", hypha::advisory);
    imu.emplace_back(*this, aircraft + "_imu");
    counted.emplace_back(*this, aircraft + "_counted");
    fix.emplace_back(*this, aircraft + "_fix");
    odometry.emplace_back(*this, aircraft + "_odometry");
  }
  kid_.playAlone(hypha::config().required<bool>("kid_plays_alone"));

  plant_.reset(Vec3(setup.kid.at.x(), setup.kid.at.y(), setup.kid.hand_height));
  std::array<Rotors, kAircraft> hover;
  for (Rotors& each : hover) {
    each.fill(setup.aircraft.uav_mass * setup.aircraft.gravity / 4);
  }
  this->move(hover);  // once, for the sensors to feel what they will

  const hypha::ConfigView   clock = hypha::config("clock");
  hypha::ClockDriverOptions driver;
  driver.start = hypha::Time::fromSeconds(clock.required<double>("start_s"));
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

void CatchSim::move(const std::array<Rotors, kAircraft>& thrusts)
{
  kid_.act(plant_);
  plant_.step(thrusts);
  kid_.judge(plant_);
}

hypha::State CatchSim::step(const hypha::CycleTime& time)
{
  if (!flies_ && std::ranges::all_of(rotors, [](const auto& port) { return port.usable(); })) {
    flies_ = true;
    HYPHA_LOG_INFO("All three aircraft fly: the game begins");
  }
  if (throw_now.fresh()) {
    kid_.throwNow(!throw_now->data);
  }
  if (flies_) {
    std::array<Rotors, kAircraft> thrusts{};
    for (int i = 0; i < kAircraft; ++i) {
      for (size_t r = 0; r < 4 && rotors[i].usable(); ++r) {
        const double speed = rotors[i]->speed[r];
        thrusts[i][r] = std::isfinite(speed) ? setup_.aircraft.thrustOf(std::clamp(speed, 0.0, setup_.aircraft.rotor_speed_max)) : 0.0;
      }
    }
    this->move(thrusts);
  }
  this->measure(time);
  this->show(time);
  ++steps_;
  return hypha::ready();
}

void CatchSim::measure(const hypha::CycleTime& time)
{
  const auto send = [&](auto& port, auto message) {
    message.header.stamp = time.stamp;
    port.send(message);
  };
  // the slow ones first: whoever wakes for a fast one has them
  if (steps_ % kSlowEvery == 0) {
    for (int i = 0; i < kAircraft; ++i) {
      send(fix[i], slung_load::toMessage(sensors_.fix(i)));
    }
    if (flies_) {
      if (const auto sample = sensors_.ranges()) {
        slung_load_msgs::Ranges message;
        std::ranges::copy(sample->ranges, message.range.begin());
        message.header.stamp = hypha::toRosTime(time.now - hypha::Duration::fromSeconds(plant_.time() - sample->time));
        ball_ranges.send(message);
      }
      if (const auto pictures = sensors_.sights()) {
        play_catch_msgs::Sights message = toMessage(*pictures);
        message.header.stamp = hypha::toRosTime(time.now - hypha::Duration::fromSeconds(plant_.time() - pictures->time));
        sights.send(message);
      }
    }
  }
  for (int i = 0; i < kAircraft && steps_ % kFastEvery == 0; ++i) {
    slung_load_msgs::RotorSpeeds speeds;
    std::ranges::copy(sensors_.rotorSpeeds(i), speeds.speed.begin());
    send(counted[i], speeds);
    send(imu[i], slung_load::toMessage(sensors_.imu(i)));
  }
  if (steps_ % kPushEvery == 0) {
    play_catch_msgs::BallPush push;
    push.size = sensors_.ballPush();
    send(ball_push, push);
  }
}

void CatchSim::show(const hypha::CycleTime& time)
{
  if (steps_ % kShowEvery == 0) {
    for (int i = 0; i < kAircraft; ++i) {
      nav_msgs::Odometry message = slung_load::toMessage(plant_.aircraft(i));
      message.header.stamp = time.stamp;
      message.child_frame_id = "aircraft" + std::to_string(i + 1);
      odometry[i].send(message);
    }
    UavState state;
    state.position = plant_.ball().position;
    state.velocity = plant_.ball().velocity;
    nav_msgs::Odometry message = slung_load::toMessage(state);
    message.header.stamp = time.stamp;
    message.child_frame_id = "ball";
    ball.send(message);
  }
  if (steps_ % kNetEvery == 0) {
    play_catch_msgs::Net message = toMessage(plant_.net(), setup_.net.edges);
    message.header.stamp = time.stamp;
    net.send(message);
  }
  for (; scored_ < kid_.scores().size(); ++scored_) {
    const Score&           result = kid_.scores()[scored_];
    play_catch_msgs::Score message;
    message.header.stamp = time.stamp;
    message.within_reach = result.within_reach;
    message.caught = result.caught;
    message.returned = result.returned;
    message.crash = result.crash;
    message.miss = result.miss;
    message.speed = result.speed;
    score.send(message);
    HYPHA_LOG_INFO("Throw {}: {}", scored_ + 1,
                   result.crash ? "something touched an aircraft" : result.returned ? "caught and thrown back" : result.caught ? "caught, and thrown wide" : "not caught");
  }
}

}  // namespace play_catch
