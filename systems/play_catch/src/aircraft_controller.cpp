#include "play_catch/aircraft_controller.h"

#include <hypha/hypha.h>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace play_catch {

namespace {

constexpr double kUpLeast = 0.3;     // of its weight: the force it wants has at least that upward
constexpr double kAsideMost = 2.75;  // the tangent of 70 degrees: and no more than that to the side
constexpr double kOffMost = 0.2;        // m: what has been dragged farther off its path does not rush back any harder
constexpr double kLongestStep = 0.02;  // s
constexpr double kDifference = 0.01;   // s, for the slopes of the path's force
constexpr double kPullMost = 3.0;      // of its weight
constexpr double kYawMost = 0.15;      // of the torque that its rotors have about z

}  // namespace

Gains Gains::load(const std::string& path)
{
  const hypha::ConfigFile file(path);
  const auto gain = [&](const char* key) { return file.view("gains").required<double>(key, hypha::constraints::positive()); };
  return {gain("position"), gain("velocity"), gain("tilt"), gain("tilt_rate"), gain("heading"), gain("heading_rate"), gain("pull_time_s"), gain("rotor_time_s")};
}

Vec3 AircraftController::forceAt(double time) const
{
  return vehicle_.uav_mass * (path_->at(time).acceleration + Vec3(0, 0, vehicle_.gravity)) - pull_;
}

std::optional<Rotors> AircraftController::step(double time, const UavState& state, const std::optional<Felt>& felt)
{
  const double weight = vehicle_.uav_mass * vehicle_.gravity;
  const double dt = time_ ? std::clamp(time - *time_, 0.0, kLongestStep) : 0.0;
  time_ = time;
  if (felt) {
    double thrust = 0;
    for (const double speed : felt->rotor_speeds) {
      thrust += vehicle_.thrustOf(speed);
    }
    const Vec3 pull = state.attitude * Vec3(vehicle_.uav_mass * felt->accelerometer - Vec3(0, 0, thrust));
    if (pull.allFinite()) {
      pull_ += (1.0 - std::exp(-dt / gains_.pull_time)) * (pull.cwiseMax(-kPullMost * weight).cwiseMin(kPullMost * weight) - pull_);
    }
  }
  if (!path_) {
    return std::nullopt;
  }

  const Path::Knot want = path_->at(time);
  const Vec3       off = want.position - state.position;
  Vec3             force = this->forceAt(time) + vehicle_.uav_mass * (gains_.position * off * std::min(1.0, kOffMost / std::max(off.norm(), 1e-9)) +
                                                                     gains_.velocity * (want.velocity - state.velocity));
  force.z() = std::max(force.z(), kUpLeast * weight);
  force.head<2>() *= std::min(1.0, kAsideMost * force.z() / std::max(force.head<2>().norm(), 1e-9));

  // how the direction of the force turns along the path
  const Vec3 before = this->forceAt(time - kDifference).normalized(), here = this->forceAt(time).normalized(),
             after = this->forceAt(time + kDifference).normalized();
  const Vec3 rate = here.cross(after - before) / (2 * kDifference);
  const Vec3 spin_up = here.cross(after - 2 * here + before) / (kDifference * kDifference);

  const Eigen::Quaterniond to_body = state.attitude.conjugate();
  const Vec3               up = state.attitude * Vec3::UnitZ(), axis = up.cross(force.normalized());
  const double             sine = axis.norm();
  const Vec3               error = sine > 1e-9 ? Vec3(std::atan2(sine, up.dot(force.normalized())) / sine * (to_body * axis)) : Vec3::Zero();
  Vec3 turn = gains_.tilt * error + gains_.tilt_rate * (to_body * rate - state.rate) + to_body * spin_up;
  const Vec3 nose = state.attitude * Vec3::UnitX();
  turn.z() = -gains_.heading * std::atan2(nose.y(), nose.x()) - gains_.heading_rate * state.rate.z();

  Vec3 torque = vehicle_.uav_inertia.cwiseProduct(turn) + state.rate.cross(vehicle_.uav_inertia.cwiseProduct(state.rate)) -
                vehicle_.uav_hook.cross(to_body * pull_);
  const double yaw_most = kYawMost * 4 * vehicle_.rotor_max * vehicle_.yaw_ratio;
  torque.z() = std::clamp(torque.z(), -yaw_most, yaw_most);
  Rotors thrusts = slung_load::allocate(vehicle_, force.dot(up), torque);
  if (felt) {  // a rotor closes 1/e of a gap in its lag: a gap that is made wider is closed sooner
    const double wider = std::max(1.0, vehicle_.rotor_lag / gains_.rotor_time);
    for (size_t r = 0; r < thrusts.size(); ++r) {
      const double turns = felt->rotor_speeds[r], asked = turns + wider * (vehicle_.speedOf(thrusts[r]) - turns);
      thrusts[r] = vehicle_.thrustOf(std::clamp(asked, 0.0, vehicle_.rotor_speed_max));
    }
  }
  return thrusts;
}

}  // namespace play_catch
