#include "play_catch/setup.h"

#include <hypha/hypha.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <numbers>

namespace play_catch {

namespace {

namespace constraints = hypha::constraints;

Vec3 vector(const hypha::ConfigView& table, const std::string& key)
{
  const auto values = table.required<std::array<double, 3>>(key);
  return {values[0], values[1], values[2]};
}

std::array<double, 2> span(const hypha::ConfigView& table, const std::string& key, const std::string& path)
{
  const auto values = table.required<std::array<double, 2>>(key);
  if (!(values[0] > 0) || !(values[1] >= values[0])) {
    throw hypha::ConfigError(path + ": " + key + " is not a span of time");
  }
  return values;
}

}  // namespace

Setup Setup::load(const std::string& path)
{
  const hypha::ConfigFile file(path);
  if (const auto like = file.view("").optional<std::string>("like")) {
    Setup setup = load(std::filesystem::path(path).replace_filename(*like));
    setup.aircraft.uav_hook = vector(file.view("aircraft"), "hook");
    return setup;
  }
  const auto positive = [&](const char* table, const char* key) {
    return file.view(table).required<double>(key, constraints::positive());
  };
  Setup setup;
  auto& v = setup.aircraft;
  v.gravity = positive("", "gravity");
  v.uav_mass = positive("aircraft", "mass");
  v.uav_inertia = vector(file.view("aircraft"), "inertia");
  v.uav_hook = vector(file.view("aircraft"), "hook");
  v.uav_area = positive("aircraft", "drag_area");
  setup.aircraft_radius = positive("aircraft", "radius");
  v.arm = positive("rotors", "arm");
  v.rotor_max = positive("rotors", "thrust_max");
  v.yaw_ratio = positive("rotors", "yaw_ratio");
  v.rotor_speed_max = positive("rotors", "speed_max");
  v.rotor_lag = positive("rotors", "lag");
  v.air_density = positive("air", "density");

  setup.net = {positive("net", "side"), positive("net", "mass"), positive("net", "string"),
               file.view("net").required<double>("pocket", constraints::nonNegative()),
               static_cast<int>(file.view("net").required<int64_t>("edges", constraints::range(2, 32))),
               positive("net", "drag_area")};
  setup.wake = positive("rotors", "wake");
  setup.wind = file.view("air").required<double>("wind", constraints::nonNegative());
  setup.ball = {positive("ball", "radius"), positive("ball", "mass"), positive("ball", "drag_area")};
  setup.wait = vector(file.view("field"), "wait");

  const auto kid = file.view("kid");
  const auto at = kid.required<std::array<double, 2>>("at");
  setup.kid = {.at = {at[0], at[1]},
               .hand_height = positive("kid", "hand_height"),
               .hand_off = positive("kid", "hand_off"),
               .reach = positive("kid", "reach"),
               .swing = positive("kid", "swing_s"),
               .chest_height = positive("kid", "chest_height"),
               .arms = positive("kid", "arms"),
               .speed_most = positive("kid", "speed_most"),
               .flight = span(kid, "flight_s", path),
               .wait = span(kid, "wait_s", path)};

  const auto stations = file.view("stations").list("at");
  if (stations.size() != setup.stations.size()) {
    throw hypha::ConfigError(path + ": [stations] at names " + std::to_string(stations.size()) + " stations, not four");
  }
  size_t next = 0;
  for (const hypha::ConfigView station : stations) {
    setup.stations[next++] = vector(station, "point");
  }
  setup.late = positive("stations", "late_s");

  v.noise = {.gyro = positive("sensors", "gyro"),
             .gyro_bias = positive("sensors", "gyro_bias"),
             .accelerometer = positive("sensors", "accelerometer"),
             .accelerometer_bias = positive("sensors", "accelerometer_bias"),
             .position = positive("sensors", "position"),
             .velocity = positive("sensors", "velocity"),
             .heading = positive("sensors", "heading_deg") * std::numbers::pi / 180,
             .range = 0,
             .tension = 0};
  setup.range_noise = positive("sensors", "range");
  setup.range_bias = positive("sensors", "range_bias");
  setup.position_time = positive("sensors", "position_time_s");
  setup.sight_noise = positive("sensors", "sight_deg") * std::numbers::pi / 180;
  setup.sight_bias = positive("sensors", "sight_bias_deg") * std::numbers::pi / 180;
  setup.sight_late = positive("sensors", "sight_late_s");
  return setup;
}

std::string worldFile()
{
  const std::string file = hypha::config().path("world_file");
  const char*       other = std::getenv("PLAY_CATCH_WORLD");
  return other == nullptr ? file : std::filesystem::path(file).replace_filename(other).string();
}

Vec3 Setup::cornerDirection(int i)
{
  const double angle = std::numbers::pi * (1.0 + 2.0 * i / kAircraft);
  return {std::cos(angle), std::sin(angle), 0.0};
}

Vec3 Setup::hookOf(int i) const
{
  const Vec3& hook = aircraft.uav_hook;
  const Vec3  inward = -cornerDirection(i);
  return hook.x() * inward + hook.y() * Vec3::UnitZ().cross(inward) + hook.z() * Vec3::UnitZ();
}

void Flight::fly(const Setup& setup, double time)
{
  constexpr double kStep = 0.01;
  const int        steps = std::max(1, static_cast<int>(std::ceil(std::abs(time) / kStep - 1e-9)));
  const double     h = time / steps;
  for (int k = 0; k < steps; ++k) {  // the midpoint rule
    const Vec3 half = velocity + h / 2 * setup.ballAcceleration(velocity);
    position += h * half;
    velocity += h * setup.ballAcceleration(half);
  }
}

std::optional<Vec3> fall(const Setup& setup, const Flight& now, double height)
{
  constexpr double kStep = 0.02, kLongest = 3.0;
  Flight           ball = now;
  for (double t = 0; t < kLongest; t += kStep) {
    const Flight before = ball;
    ball.fly(setup, kStep);
    if (ball.velocity.z() < 0 && ball.position.z() < height) {
      if (before.position.z() < height) {
        return std::nullopt;  // it is below already
      }
      const double part = (before.position.z() - height) / (before.position.z() - ball.position.z());
      const Vec3   place = before.position + part * (ball.position - before.position);
      return Vec3(place.x(), place.y(), t + part * kStep);
    }
  }
  return std::nullopt;
}

std::optional<Vec2> missOf(const Setup& setup, const Flight& ball)
{
  const double speed = ball.velocity.x();
  if (!(speed > 1.0)) {
    return std::nullopt;
  }
  // a little later or earlier than it was last seen, by its height above the ground
  Flight there = ball;
  there.fly(setup, std::clamp((setup.kid.at.x() - there.position.x()) / speed, -0.3, 0.5));
  const Vec3 off = there.position - setup.kid.chest();
  // too high there is too far: as much as it is above, it would come down farther
  const double too_far = off.z() * std::abs(there.velocity.x()) / std::max(1.0, -there.velocity.z());
  if (std::abs(too_far) > 2.0 || std::abs(off.y()) > 2.0) {
    return std::nullopt;  // that was no aim
  }
  return Vec2(too_far, off.y());
}

}  // namespace play_catch
