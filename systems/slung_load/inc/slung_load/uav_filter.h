#pragma once

/// @file
/// UavFilter: where an aircraft is, from its IMU and a slower fix of its position, velocity and heading.

#include "slung_load/error_state.h"
#include "slung_load/measurements.h"
#include "slung_load/uav_controller.h"

#include <optional>

namespace slung_load {

class UavFilter
{
public:
  explicit UavFilter(const Vehicle& vehicle) : gravity_(vehicle.gravity), noise_(vehicle.noise) {}

  /// Samples of the past are left out, and those that cannot be. After a gap of more than 0.1 s it starts again, with
  /// the next fix.
  void imu(double time, const Imu& sample);
  /// It counts for the time of the last sample of the IMU, a little later than its own, and once. One that is far from what
  /// is expected is refused, until ten in a row say the same.
  void fix(double time, const Fix& fix);

  /// Of the last sample of the IMU that counted; 0 before there was one.
  double time() const
  {
    return time_.value_or(0.0);
  }
  /// At that time. Nothing before there was a fix. Without any more of them it gets worse, and estimate().p says how much.
  std::optional<UavState> state() const;

  struct Estimate
  {
    static constexpr int kErrors = 15;
    using Error = Eigen::Matrix<double, kErrors, 1>;

    Vec3               position{Vec3::Zero()}, velocity{Vec3::Zero()};
    Eigen::Quaterniond attitude{Eigen::Quaterniond::Identity()};
    Vec3               gyro_bias{Vec3::Zero()}, accelerometer_bias{Vec3::Zero()};

    Estimate moved(const Error& by) const;
    Error    from(const Estimate& other) const;
  };
  const ErrorState<Estimate>& estimate() const
  {
    return estimate_;
  }

private:
  double                gravity_;
  SensorNoise           noise_;
  ErrorState<Estimate>  estimate_;
  std::optional<double> time_;  ///< of the last sample
  Imu                   last_;
  bool                  fixed_{false};
  std::optional<double> fix_time_;
  int                   refused_{0};  ///< fixes in a row
};

}  // namespace slung_load
