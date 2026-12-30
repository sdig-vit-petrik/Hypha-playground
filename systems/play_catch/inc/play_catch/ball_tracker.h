#pragma once

/// @file
/// BallTracker: where the ball is and where it will come down, from its distances to four stations and from how hard it is
/// pushed. A ball in the air is pushed by the air only: so it says itself when it was let go and when it has landed.
///
/// The stations' distances are off by something that stays. It is estimated along with the ball, and what a flight has
/// taught is kept for the next one. So is how much the air slows the ball, which its accelerometer feels while it flies.

#include "play_catch/setup.h"

#include "slung_load/error_state.h"

#include <optional>

namespace play_catch {

using Ranges = std::array<double, kStations>;  ///< m, from each station to the ball

/// Where a ball comes down through a height.
struct Crossing
{
  double          time;  ///< on the clock of the samples
  Vec2            place;
  Eigen::Matrix2d covariance;
  /// The larger deviation of the two.
  double deviation() const;
};

struct BallState
{
  bool   flying{false};
  int    flights{0};     ///< that it has been let go
  double since{0.0};     ///< when it was let go, or has landed
  double time{0.0};      ///< of the estimate
  Flight ball{Vec3::Zero(), Vec3::Zero()};
  double deviation{0.0};  ///< of its place, the largest of the three axes, m
  double drag{1.0};       ///< how much more the air slows it than the file of the world says, as a factor
};

class BallTracker
{
public:
  explicit BallTracker(const Setup& setup);

  /// How hard it is pushed, m/s^2. Samples of the past and those that cannot be are left out.
  void push(double time, double size);
  /// Distances that were measured at @p time; they may come late.
  void ranges(double time, const Ranges& ranges);
  /// Somebody else knows where the ball lies, to @p deviation. It teaches how far off the stations are; once for each rest counts.
  void lies(const Vec3& where, double deviation);

  BallState state() const;
  /// Of a ball in the air; nothing for one that lies, or does not get up there.
  std::optional<Crossing> crossing(double height) const;

  struct Estimate
  {
    static constexpr int kErrors = 6 + kStations;
    using Error = Eigen::Matrix<double, kErrors, 1>;
    Error x{Error::Zero()};  ///< place, velocity, and how much too long each station measures

    Estimate moved(const Error& by) const
    {
      return {x + by};
    }
    Error from(const Estimate& other) const
    {
      return x - other.x;
    }
    Flight flight() const
    {
      return {x.head<3>(), x.segment<3>(3)};
    }
  };
  const slung_load::ErrorState<Estimate>& estimate() const
  {
    return estimate_;
  }

private:
  /// It flies and feels only the air.
  void feel(double push);
  Vec3 hand() const
  {
    return {setup_.kid.at.x(), setup_.kid.at.y(), setup_.kid.hand_height};
  }
  void letGo(double time);
  void landed(double time);
  /// Forgets place or velocity, from @p first on: nothing is known of them any more but @p value, to @p deviation.
  void forget(int first, const Vec3& value, const Vec3& deviation);

  Setup                            setup_;
  slung_load::ErrorState<Estimate> estimate_;
  bool                             flying_{false};
  int                              flights_{0};
  double                           since_{0.0};
  std::optional<double>            time_, heard_, ranged_;  ///< of the estimate, of the last push and of the last distances
  int                              alike_{0};               ///< pushes in a row that say that it is now the other way
  double                           first_{0.0};             ///< the time of the first of them
  bool                             told_{false};            ///< where it lies
  double                           drag_area_;              ///< that of the file; setup_ has what has been learnt
  double                           felt_, foreseen_;        ///< m^2/s^4: sums over the samples, of push times foreseen push, and of its square
};

}  // namespace play_catch
