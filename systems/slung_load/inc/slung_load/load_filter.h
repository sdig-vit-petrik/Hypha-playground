#pragma once

/// @file
/// LoadFilter: how the load hangs and what pulls at it, from its IMU, the four aircraft, their load cells and the ranges
/// between the ends of the cables.
///
/// Two things carry it beyond a common inertial filter. A taut cable is as long as its tension says, which is a better range
/// than the measured one. And the pulls, the weight and the air have to add up to what the IMU feels: that shows how the load
/// is tilted, how heavy it is and where the wind comes from, and by the torques also how it is turned about the vertical,
/// which no distance shows.

#include "slung_load/error_state.h"
#include "slung_load/measurements.h"
#include "slung_load/uav_controller.h"

#include <optional>

namespace slung_load {

class LoadFilter
{
public:
  explicit LoadFilter(const Vehicle& vehicle) : vehicle_(vehicle) {}

  // What is not finite, cannot be, or is no newer than the last of its kind is left out.
  void uav(int i, double time, const UavState& state);
  void tension(int i, double time, double newtons);
  /// It starts as a load that hangs still, once all aircraft and tensions are there and nothing moves. While one of them is
  /// silent the IMU alone carries it on. A gap between two samples is bridged up to 0.3 s; after a longer one, or when it no
  /// longer knows where the load is, it starts again.
  void imu(double time, const Imu& sample);
  void range(int i, double time, double metres);

  /// Of the last sample of the IMU that counted; 0 before there was one.
  double time() const
  {
    return time_.value_or(0.0);
  }
  /// The formation at that time, as the MPC wants it; the angular accelerations of the cables
  /// are zero. Nothing before the start, or when an aircraft or a load cell has been silent for 0.2 s.
  std::optional<State> formation() const;
  Outside              outside() const
  {
    return {estimate_.x.mass, estimate_.x.wind};
  }

  struct Estimate
  {
    static constexpr int kErrors = 22;
    using Error = Eigen::Matrix<double, kErrors, 1>;

    Vec3               position{Vec3::Zero()}, velocity{Vec3::Zero()};
    Eigen::Quaterniond attitude{Eigen::Quaterniond::Identity()};
    Vec3               rate{Vec3::Zero()};  ///< body
    Vec3               gyro_bias{Vec3::Zero()}, accelerometer_bias{Vec3::Zero()};
    Vec3               wind{Vec3::Zero()};
    double             mass{0.0};

    Estimate moved(const Error& by) const;
    Error    from(const Estimate& other) const;
  };
  const ErrorState<Estimate>& estimate() const
  {
    return estimate_;
  }

private:
  struct Hook
  {
    Vec3 position, velocity, acceleration{Vec3::Zero()};
  };
  struct Aircraft
  {
    std::optional<double> time;
    Hook                  hook;  ///< at that time
    double                tension{0.0};
    std::optional<double> tension_time, range_time;
  };
  Hook uavHook(int i) const;  ///< at the time of the last sample
  Hook loadHook(const Estimate& x, int i) const;
  Vec3 pull(const Estimate& x, int i) const;  ///< of cable i on the load, world
  bool start(const Imu& sample);
  bool heard(int i) const;  ///< aircraft i and its load cell, just now
  /// One step to @p time. @p guessed: the sample lies between two that were measured.
  void advance(double time, const Imu& sample, bool guessed);
  void lengths();

  Vehicle                      vehicle_;
  ErrorState<Estimate>         estimate_;
  std::array<Aircraft, kUavs> aircraft_;
  std::optional<double>        time_;
  Imu                          last_{};
  double                       complete_{0.0};  ///< when all was last heard
  double                       lengths_{0.0};   ///< when the cables' lengths last counted
  bool                         started_{false};
};

}  // namespace slung_load
