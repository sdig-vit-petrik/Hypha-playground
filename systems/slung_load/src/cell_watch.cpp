#include "slung_load/cell_watch.h"

#include <algorithm>
#include <cmath>

namespace slung_load {

namespace {

constexpr double kSmooth = 0.02;         // s, over which the difference is taken
constexpr double kCounts = 2.0;          // times the most: no more of one sample, for a cable that snaps tight is no lie
constexpr double kOffMost = 2.5;         // N, by which an honest cell and the rest differ
constexpr double kWind = 5.0;            // m/s: that much of the air's drag on the aircraft is not known either
constexpr double kAgreeing = 0.5;        // s, after which a cell that has lied is believed again
constexpr double kLearning = 1.0;        // s of thrust, before which nothing is judged
constexpr double kFactorTime = 30.0;     // s, over which the strength of the rotors is learnt: a cell that drifts is faster,
constexpr double kFactorOff = 0.2;       // no further than this,
constexpr double kThrustToLearn = 10.0;  // and from no less than this, N
constexpr double kStepMost = 0.01;       // s: a longer one counts as this

}  // namespace

bool CellWatch::believes(double time, double newtons, const Felt& felt, double speed)
{
  double thrust = 0;
  for (double rotor : felt.rotor_speeds) {
    thrust += vehicle_.thrustOf(rotor);
  }
  const Vec3 all = vehicle_.uav_mass * felt.accelerometer;  // that acts on the aircraft but its weight, body
  if (!std::isfinite(newtons)) {
    return false;
  }
  if (!std::isfinite(thrust) || !all.allFinite() || !std::isfinite(speed)) {
    return !lies_;
  }
  const double dt = time_ ? std::clamp(time - *time_, 0.0, kStepMost) : 0.0;
  time_ = time;
  const double most = kOffMost + 0.5 * vehicle_.air_density * vehicle_.uav_area * kWind * (2 * speed + kWind);
  const double off = newtons - (all - Vec3(0, 0, factor_ * thrust)).norm();
  off_ += dt / kSmooth * (std::clamp(off, -kCounts * most, kCounts * most) - off_);
  agrees_ = std::abs(off_) < most / 2 ? agrees_ + dt : 0.0;
  lies_ = lies_ ? agrees_ < kAgreeing : learnt_ > kLearning && std::abs(off_) > most;
  if (!lies_ && thrust > kThrustToLearn) {
    // the cable pulls down, and as much as the cell says
    const double down = std::sqrt(std::max(0.0, newtons * newtons - all.head<2>().squaredNorm()));
    learnt_ += dt;  // the mean at first
    factor_ += dt / std::clamp(learnt_, kStepMost, kFactorTime) * (std::clamp((all.z() + down) / thrust, 1.0 - kFactorOff, 1.0 + kFactorOff) - factor_);
  }
  return !lies_;
}

}  // namespace slung_load
