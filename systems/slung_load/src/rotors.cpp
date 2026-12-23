#include "slung_load/rotors.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace slung_load {

namespace {

// The rotors stand at 45, 135, 225 and 315 degrees from the nose; those of a pair of opposite ones turn alike.
constexpr std::array<double, 4> kForward{1, -1, -1, 1}, kLeft{1, 1, -1, -1}, kTurn{1, -1, 1, -1};

}  // namespace

Eigen::Vector4d wrench(const Vehicle& vehicle, const Rotors& thrusts)
{
  const double    place = vehicle.arm / std::numbers::sqrt2;
  Eigen::Vector4d result = Eigen::Vector4d::Zero();
  for (size_t r = 0; r < 4; ++r) {
    result += thrusts[r] * Eigen::Vector4d(1, place * kLeft[r], -place * kForward[r], vehicle.yaw_ratio * kTurn[r]);
  }
  return result;
}

Rotors allocate(const Vehicle& vehicle, double thrust, const Vec3& torque)
{
  const double place = vehicle.arm / std::numbers::sqrt2;
  Rotors       tilt, result;
  for (size_t r = 0; r < 4; ++r) {
    tilt[r] = (kLeft[r] * torque.x() - kForward[r] * torque.y()) / (4 * place);
  }
  const auto [low, high] = std::ranges::minmax(tilt);
  const double part = std::min(1.0, vehicle.rotor_max / std::max(high - low, 1e-9));
  const double base = std::clamp(thrust / 4, -part * low, std::max(-part * low, vehicle.rotor_max - part * high));
  const double yaw = torque.z() / (4 * vehicle.yaw_ratio);
  double       yaw_part = 1.0;
  for (size_t r = 0; r < 4; ++r) {
    result[r] = std::clamp(base + part * tilt[r], 0.0, vehicle.rotor_max);
    const double change = yaw * kTurn[r];
    const double room = change > 0 ? vehicle.rotor_max - result[r] : result[r];
    yaw_part = std::min(yaw_part, room / std::max(std::abs(change), 1e-9));
  }
  for (size_t r = 0; r < 4; ++r) {
    result[r] += yaw_part * yaw * kTurn[r];
  }
  return result;
}

}  // namespace slung_load
