#pragma once

/// @file
/// LoadSense: where the load is, from the aircraft alone.
///
/// The pulls of the cables move the load, and the aircraft feel them. That carries an estimate on without anything on the load. What it drifts
/// is taken back by the lengths of the taut cables and, while there is one and nothing speaks against it, by the estimate of the
/// load's own filter. So neither a load cell that lies nor a load that is silent ends the formation.

#include "indi_uav.h"
#include "slung_load/error_state.h"

namespace slung_load::lab {

class LoadSense
{
public:
  struct Estimate
  {
    static constexpr int kErrors = 15;
    using Error = Eigen::Matrix<double, kErrors, 1>;

    Vec3               position{Vec3::Zero()}, velocity{Vec3::Zero()};
    Eigen::Quaterniond attitude{Eigen::Quaterniond::Identity()};
    Vec3               rate{Vec3::Zero()};  ///< body
    Vec3               wind{Vec3::Zero()};  ///< the load's own filter takes a strong one for a push, and does not learn it

    Estimate moved(const Error& by) const
    {
      return {position + by.segment<3>(0), velocity + by.segment<3>(3), (turnBy(by.segment<3>(6)) * attitude).normalized(), rate + by.segment<3>(9),
              wind + by.segment<3>(12)};
    }
    Error from(const Estimate& o) const
    {
      Error e;
      e << position - o.position, velocity - o.velocity, rotationVector(attitude * o.attitude.conjugate()), rate - o.rate, wind - o.wind;
      return e;
    }
  };

  explicit LoadSense(const Vehicle& vehicle) : v_(vehicle) {}

  bool started() const { return time_.has_value(); }
  double time() const { return time_.value_or(0); }
  const Estimate& estimate() const { return filter_.x; }

  /// @param uavs   and @param pulls, of the same time as @p time
  /// @param calm   nothing pushes that is no wind, as far as is known: only then the wind is learnt
  void step(double time, const std::array<UavState, 4>& uavs, const std::array<Vec3, 4>& pulls, double mass, bool calm)
  {
    if (!time_ || time <= *time_) {
      return;
    }
    const double dt = std::min(time - *time_, 0.02);
    time_ = time;
    calm_ = calm ? calm_ + dt : 0.0;
    this->keepWind();
    std::array<Vec3, 4>&   hooks = hooks_;
    std::array<double, 4>& size = size_;
    for (int i = 0; i < 4; ++i) {
      hooks[i] = uavs[i].position + uavs[i].attitude * v_.uav_hook, size[i] = pulls[i].norm();
      size[i] = size[i] < 1.0 ? 0.0 : size[i];
    }
    Estimate::Error noise;
    noise << Vec3::Constant(1e-10), Vec3::Constant(std::pow(kForce * dt, 2)), Vec3::Constant(1e-12), Vec3::Constant(std::pow(kSpin * dt, 2)),
      kWindWalk.cwiseAbs2() * dt;
    filter_.predict(
      [&](Estimate x) {
        Vec3 force = v_.drag(v_.load_area, x.velocity, x.wind), torque = -x.rate.cross(v_.load_inertia.cwiseProduct(x.rate));
        for (int i = 0; i < 4; ++i) {
          const Vec3 lever = x.attitude * v_.load_hooks[i], up = (hooks[i] - x.position - lever).normalized() * size[i];
          force += up, torque += v_.load_hooks[i].cross(x.attitude.conjugate() * up);
        }
        const Vec3 acceleration = force / mass - Vec3(0, 0, v_.gravity);
        x.position += dt * x.velocity + dt * dt / 2 * acceleration;
        x.velocity += dt * acceleration;
        x.attitude = (x.attitude * turnBy(dt * x.rate)).normalized();
        x.rate += dt * torque.cwiseQuotient(v_.load_inertia);
        return x;
      },
      noise);
    if (++count_ % kEvery == 0) {
      for (int i = 0; i < 4; ++i) {
        if (size[i] < 1.5) {
          continue;
        }
        const double length = v_.cable_length + size[i] / kStiffness;
        filter_.correct<1>(
          [&](const Estimate& x) { return Eigen::Matrix<double, 1, 1>(length - (x.position + x.attitude * v_.load_hooks[i] - hooks[i]).norm()); },
          Eigen::Matrix<double, 1, 1>(std::hypot(kLength, 0.4 * size[i] / kStiffness)));
      }
    }
  }

  /// The estimate of the load's own filter, moved on to the time of this one.
  void hear(double time, const Estimate& other)
  {
    if (!time_) {
      time_ = time;
      filter_.x = other;
      Estimate::Error deviation;
      deviation << Vec3::Constant(0.02), Vec3::Constant(0.05), Vec3::Constant(0.02), Vec3::Constant(0.05), kWind;
      filter_.p = deviation.cwiseAbs2().asDiagonal();
      return;
    }
    if ((count_ % kEvery != kEvery / 2 && count_ % kEvery != 0) || !this->fits(other)) {
      return;
    }
    Eigen::Matrix<double, 12, 1> deviation;
    deviation << Vec3::Constant(0.015), Vec3::Constant(0.03), Vec3::Constant(0.01), Vec3::Constant(0.03);
    const bool taken = filter_.correct<12>([&](const Estimate& x) { return Eigen::Matrix<double, 12, 1>(other.from(x).head<12>()); }, deviation, kOffMost);
    refused_ = taken ? 0 : refused_ + 1;
    if (refused_ > 5) {  // something has pushed the load that no aircraft could feel
      const Vec3 wind = filter_.x.wind;
      filter_.x = other, filter_.x.wind = wind, refused_ = 0;
    }
  }

private:
  /// Takes back what was learnt of the wind since the last step if something else was there to be learnt.
  void keepWind()
  {
    Vec3& wind = filter_.x.wind;
    static const double tau = knob("WSLOW", 1);
    if (calm_ > kCalm) {
      before_ += 0.002 / tau * (wind - before_);
    } else if (tau > 0.01) {
      wind_ = before_;  // it was no wind that did this, and it was learnt as one
    }
    wind = calm_ > kCalm ? Vec3(wind.cwiseMax(-kWindMost).cwiseMin(kWindMost)) : wind_;
    wind_ = wind;
  }

  /// No load can be farther from an aircraft than its cable is long, nor nearer when that is taut.
  bool fits(const Estimate& x) const
  {
    for (int i = 0; i < 4; ++i) {
      const double left = (x.position + x.attitude * v_.load_hooks[i] - hooks_[i]).norm() - v_.cable_length;
      if (left > kMiss || (left < -kMiss && size_[i] > 2.0)) {
        return false;
      }
    }
    return true;
  }

  static constexpr double kCalm = 0.1;                // s
  static constexpr double kMiss = 0.15;               // m
  static constexpr double kForce = 0.4, kSpin = 3.0;  // m/s^2, rad/s^2, that one sample of the pulls leaves open
  inline static const Vec3 kWind{3, 3, 0.2}, kWindWalk{knob("WW", 0.7), knob("WW", 0.7), 0.05};  // m/s, and per root second
  inline static const Vec3 kWindMost{15, 15, 1};
  static constexpr double kLength = 0.05, kStiffness = 1000;
  static constexpr int    kEvery = 10;                // samples, between two corrections
  static constexpr double kOffMost = 4.0;             // deviations

  Vehicle               v_;
  ErrorState<Estimate>  filter_;
  std::optional<double> time_;
  std::array<Vec3, 4>   hooks_;
  std::array<double, 4> size_{};  ///< N, of the pulls
  long                  count_{0};
  int                   refused_{0};
  double                calm_{1};
  Vec3                  wind_{Vec3::Zero()}, before_{Vec3::Zero()};
};

}  // namespace slung_load::lab
