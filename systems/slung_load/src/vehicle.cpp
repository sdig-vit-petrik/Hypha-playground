#include "slung_load/vehicle.h"

#include <hypha/hypha.h>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace slung_load {

namespace {

namespace constraints = hypha::constraints;

Vec3 vector(const hypha::ConfigView& table, const std::string& key)
{
  const std::array<double, 3> values = table.required<std::array<double, 3>>(key);
  return {values[0], values[1], values[2]};
}

}  // namespace

void normalize(State& x)
{
  x.segment<4>(at::attitude).normalize();
  for (int i = 0; i < kUavs; ++i) {
    x.segment<3>(at::cable(i)).normalize();
  }
}

double Vehicle::speedOf(double thrust) const
{
  return rotor_speed_max * std::sqrt(std::max(0.0, thrust) / rotor_max);
}

Vehicle Vehicle::load(const std::string& path)
{
  const hypha::ConfigFile file(path);
  const auto              positive = [&](const char* table, const char* key) {
    return file.view(table).required<double>(key, constraints::positive());
  };
  Vehicle v;
  v.gravity = positive("", "gravity");
  v.load_mass = positive("load", "mass");
  v.load_inertia = vector(file.view("load"), "inertia");
  if (const auto size = file.view("load").optional<std::array<double, 3>>("size")) {
    v.load_size = {(*size)[0], (*size)[1], (*size)[2]};
    if (!(v.load_size.minCoeff() > 0)) {
      throw hypha::ConfigError(path + ": [load] size is not that of a box");
    }
  }
  const auto hooks = file.view("load").list("hooks");
  if (hooks.size() != v.load_hooks.size()) {
    throw hypha::ConfigError(path + ": [load] hooks names " + std::to_string(hooks.size()) + " hooks, not four");
  }
  size_t next = 0;
  for (const hypha::ConfigView hook : hooks) {
    v.load_hooks[next++] = vector(hook, "at");
  }
  v.uav_mass = positive("uav", "mass");
  v.uav_inertia = vector(file.view("uav"), "inertia");
  v.uav_hook = vector(file.view("uav"), "hook");
  if (v.uav_hook.x() != 0.0 || v.uav_hook.y() != 0.0 || v.uav_hook.z() > 0.0) {
    throw hypha::ConfigError(path + ": [uav] hook is not straight below the centre of mass");
  }
  v.cable_length = positive("cable", "length");
  v.cable_stiffness = positive("cable", "stiffness");
  v.cable_damping = positive("cable", "damping");
  v.arm = positive("rotors", "arm");
  v.rotor_radius = positive("rotors", "radius");
  v.rotor_max = positive("rotors", "thrust_max");
  v.yaw_ratio = positive("rotors", "yaw_ratio");
  v.rotor_speed_max = positive("rotors", "speed_max");
  v.rotor_lag = positive("rotors", "lag");
  v.air_density = positive("air", "density");
  v.load_area = positive("air", "load_area");
  v.uav_area = positive("air", "uav_area");
  v.noise = {positive("sensors", "gyro"), positive("sensors", "gyro_bias"), positive("sensors", "accelerometer"),
             positive("sensors", "accelerometer_bias"), positive("sensors", "position"), positive("sensors", "velocity"),
             positive("sensors", "heading_deg") * std::numbers::pi / 180, positive("sensors", "range"),
             positive("sensors", "tension")};
  return v;
}

}  // namespace slung_load
