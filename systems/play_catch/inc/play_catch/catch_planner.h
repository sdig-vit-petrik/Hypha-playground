#pragma once

/// @file
/// CatchPlanner: how the net is to be held, from what is known of the ball: under it when it comes, still while it lies there,
/// and in a swing back to the kid. It learns from each throw how to aim the next.

#include "play_catch/ball_tracker.h"
#include "play_catch/course.h"

#include <optional>
#include <string>

namespace play_catch {

struct Tuning
{
  struct Catch
  {
    double radius, close, above, behind, lean, along, carry, carry_time, brake, last, acceleration_most;
  } catching;
  struct Hold
  {
    double radius;
    Vec3   hooks;
    double move, settle, sag;
  } hold;
  struct Throw
  {
    double length, forward;
    Vec2   velocity, acceleration;  ///< towards the kid, and up
    double lean, lean_rate, radius, radius_rate, brake, lean_back, back, learn;
  } throwing;

  /// Of config/flight.toml. @throws hypha::ConfigError
  static Tuning load(const std::string& path);
};

/// What it has learnt: the next swing is so much faster, and so much more to the left.
struct Aim
{
  double faster{0.0};  ///< parts
  double left{0.0};    ///< rad
};

enum class Phase
{
  kWaiting,
  kCatching,
  kHolding,
  kThrowing
};
const char* nameOf(Phase phase);

class CatchPlanner
{
public:
  CatchPlanner(const Setup& setup, const Tuning& tuning);

  /// @p meet is where the ball comes down through meetHeight(). @p hooks is the middle of the hooks as the aircraft say it.
  void step(double time, const BallState& ball, const std::optional<Crossing>& meet, const Vec3& hooks);

  const Course& course() const
  {
    return course_;
  }
  Phase phase() const
  {
    return phase_;
  }
  const Aim& aim() const
  {
    return aim_;
  }
  static constexpr double kLiesOff = 0.06;  ///< m, how well lies() knows it
  /// Where the ball lies in the net, while it does and is still.
  std::optional<Vec3> lies() const
  {
    return lies_;
  }
  double meetHeight() const
  {
    return setup_.wait.z();
  }

  /// The pose in which it waits, and the swing that starts from the hold with that aim.
  Pose   waiting() const;
  Pose   holding() const;
  Course swing(double start, const Aim& aim) const;

private:
  void chase(double time, const Crossing& meet, const Vec3& ball_velocity);
  void hold();
  void goBack(double time);
  void learn(const Flight& ball);

  Setup                 setup_;
  Tuning                tuning_;
  double                taut_;
  Course                course_;
  Phase                 phase_{Phase::kWaiting};
  Aim                   aim_;
  std::optional<Vec3>   lies_;
  double                swing_at_{0.0};  ///< when the hold ends; 0: the ball is still being braked
  int                   played_{0};      ///< flights that are over or are not to be caught
  std::optional<int>    own_;            ///< the flight that is its own throw
  std::optional<Flight> back_;           ///< the ball on it, last seen
};

}  // namespace play_catch
