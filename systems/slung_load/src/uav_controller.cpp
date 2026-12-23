#include "slung_load/uav_controller.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace slung_load {

namespace {

// The rotors stand at 45, 135, 225 and 315 degrees from the nose; those of a pair of opposite ones turn alike.
constexpr std::array<double, 4> kForward{1, -1, -1, 1}, kLeft{1, 1, -1, -1}, kTurn{1, -1, 1, -1};

constexpr double kYawMost = 0.1;  // N m. A rotor pays 16 N for each N m about z, and needs them to hold the tilt
constexpr double kLevel = 0.94, kSteep = 0.87;  // cosines of 20 and 30 degrees: the nose is turned back below, left alone above

// Far off its path an aircraft may ask for more than a free fall. Turned over it would not come back in time: the force it
// wants has at least this upward, N, and this tangent of its angle to upright, 80 degrees. The plans need 75, and in them the 10 N hardly ever count.
constexpr double kUpLeast = 10.0, kAsideMost = 5.67;

constexpr double kGoOver = 1.4;    // s: the last trajectory has that much left

constexpr double kFactorTime = 1.0, kPushTime = 0.3;  // s, over which what is felt is smoothed
constexpr double kFactorOff = 0.2, kPushMost = 8.0;   // N in each axis: what is learnt goes no further
constexpr double kThrustToLearn = 10.0;               // N: below it a factor says nothing
constexpr double kLearnGap = 0.02;                    // s: a longer one counts as this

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

void UavController::follow(const HookTrajectory& trajectory)
{
  if (body_.empty()) {
    this->take(trajectory);
  } else {
    std::erase_if(next_, [&](const HookTrajectory& waiting) { return waiting.start >= trajectory.start - 1e-9; });
    next_.push_back(trajectory);
  }
}

void UavController::own(const HookTrajectory& path)
{
  own_ = path;
  over_ = false;
}

void UavController::take(const HookTrajectory& path)
{
  now_ = path;
  body_.follow(path);
}

void UavController::learn(double time, const UavState& state, const Vec3& pull, const Felt& felt)
{
  const double dt = learnt_ ? std::clamp(time - *learnt_, 0.0, kLearnGap) : 0.0;
  learnt_ = time;
  double thrust = 0;
  for (double speed : felt.rotor_speeds) {
    thrust += vehicle_.thrustOf(speed);
  }
  const Vec3 rest = vehicle_.uav_mass * felt.accelerometer - state.attitude.conjugate() * pull;  // rotors and air, body
  if (!rest.allFinite() || !std::isfinite(thrust)) {
    return;
  }
  if (thrust > kThrustToLearn) {
    const double factor = std::clamp(rest.z() / thrust, 1.0 - kFactorOff, 1.0 + kFactorOff);
    thrust_factor_ += dt / kFactorTime * (factor - thrust_factor_);
  }
  const Vec3 push = state.attitude * (rest - Vec3(0, 0, thrust_factor_ * thrust));
  push_ += dt / kPushTime * (push.cwiseMax(-kPushMost).cwiseMin(kPushMost) - push_);
}

std::optional<Rotors> UavController::step(
  double time, const UavState& state, std::optional<double> tension, const std::optional<Felt>& felt)
{
  const auto later = std::ranges::find_if(next_, [&](const HookTrajectory& waiting) { return time < waiting.start - 1e-9; });
  if (later != next_.begin()) {
    // one that comes too late is not gone back to
    if (const HookTrajectory& newest = *std::prev(later); !alone_ || time <= newest.start + kAlone) {
      this->take(newest);
      alone_ = over_ = false;
    }
    next_.erase(next_.begin(), later);
  }
  if (body_.empty()) {
    return std::nullopt;
  }
  alone_ = alone_ || (own_ && time > now_.start + kAlone);
  if (alone_ && !over_) {
    this->take(goOver(now_, *own_, time, kGoOver));
    over_ = true;
  }
  const Motion             want = body_.at(time);
  const Eigen::Quaterniond to_body = state.attitude.conjugate();
  const Vec3               up = state.attitude * Vec3::UnitZ();

  // the cable has the direction that is planned, and the tension it has
  const Vec3 pull = want.pull.norm() > 1e-3 ? Vec3(tension.value_or(want.pull.norm()) * want.pull.normalized()) : Vec3::Zero();
  if (felt && tension) {  // else the error of the planned pull would be learnt as wind
    learn(time, state, pull, *felt);
  }

  // The force counts on the cable's planned pull, not on the measured one: where a cable pulls more than planned the
  // aircraft gives way, and four aircraft on one load do not fight each other.
  const Vec3 acceleration = want.acceleration + gains_.position * (want.centre - state.position) +
                            gains_.velocity * (want.velocity - state.velocity);
  Vec3 force = vehicle_.uav_mass * (acceleration + Vec3(0, 0, vehicle_.gravity)) - want.pull - push_;
  force.z() = std::max(force.z(), kUpLeast);
  force.head<2>() *= std::min(1.0, kAsideMost * force.z() / std::max(force.head<2>().norm(), 1e-9));
  const double size = force.norm();
  const Vec3   up_wanted = size > 1e-3 ? Vec3(force / size) : want.up;

  // the shortest turn to the wanted direction, in the frame of the body: it has no part about z
  const Vec3   axis = up.cross(up_wanted);
  const double sine = axis.norm();
  const Vec3   error = sine > 1e-9 ? Vec3(std::atan2(sine, up.dot(up_wanted)) / sine * (to_body * axis))
                                   : (up.dot(up_wanted) < 0 ? Vec3(std::numbers::pi, 0, 0) : Vec3::Zero());
  Vec3 spin_up = gains_.tilt * error + gains_.tilt_rate * (to_body * want.rate - state.rate) + to_body * want.spin_up;
  spin_up.z() = 0;

  // here the measured tension counts: the cable turns the aircraft with what it has
  const Vec3 momentum = vehicle_.uav_inertia.cwiseProduct(state.rate);
  Vec3       torque = vehicle_.uav_inertia.cwiseProduct(spin_up) + state.rate.cross(momentum) -
                vehicle_.uav_hook.cross(to_body * pull);

  const Vec3   nose = state.attitude * Vec3::UnitX();
  const double level = std::clamp((up.z() - kSteep) / (kLevel - kSteep), 0.0, 1.0);
  const double heading = -gains_.heading * level * std::atan2(nose.y(), nose.x()) - gains_.heading_rate * state.rate.z();
  torque.z() = std::clamp(vehicle_.uav_inertia.z() * heading, -kYawMost, kYawMost);
  return allocate(vehicle_, force.dot(up) / thrust_factor_, torque / thrust_factor_);
}

}  // namespace slung_load
