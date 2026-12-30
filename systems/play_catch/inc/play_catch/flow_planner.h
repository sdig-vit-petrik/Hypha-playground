#pragma once

/// @file
/// FlowPlanner: catches the ball and throws it back in one motion. From the moment the ball comes until it is on its way back somebody
/// (a neural network; while that is trained, also its teacher) says every 20 ms how the net is to be accelerated. All else is done here: which
/// flight is played, what is seen of it, the way back, and the limits, which hold whatever is said.

#include "play_catch/ball_tracker.h"
#include "play_catch/course.h"
#include "play_catch/network.h"

#include <functional>
#include <string>

namespace play_catch {

struct FlowTuning
{
  double above, radius;      ///< while it waits: the hooks over the height at which the ball is met, m, and the radius in parts of the taut one
  double brake, brake_least; ///< s, after the throw, to a level stop
  double back;               ///< s, from there to where it waits
  double sink;               ///< m/s, at most, on the way back after a stroke
  double kid_least;          ///< m, on the ground: no aircraft is sent nearer to the kid
  double longest;            ///< s that a ball may be in the net

  /// [flow] of config/flow.toml. @throws hypha::ConfigError
  static FlowTuning load(const std::string& path);
};

class FlowPlanner
{
public:
  static constexpr double kTick = 0.02;  ///< s, between two steps
  static constexpr int    kActions = 6;  ///< the place of the middle, the two leans, the radius
  static constexpr int    kSeen = 57;

  using Action = std::array<float, kActions>;  ///< the acceleration that is asked for, in parts of the most: -1 to 1
  using Seen = std::array<float, kSeen>;

  enum class Phase
  {
    kWaiting,   ///< or on its way back
    kFlowing
  };
  /// What is known at a step. The aircraft are as they say themselves.
  struct Known
  {
    double                          time;
    BallState                       ball;
    std::optional<Crossing>         meet;  ///< where the ball comes down through meetHeight()
    std::array<UavState, kAircraft> aircraft;
    std::optional<std::array<Vec3, kAircraft>> pull{};  ///< N, world: what the net pulls each, by its own account; nothing if one is silent
  };
  /// Asked once a step while the phase is flowing.
  using Pilot = std::function<Action(const Known&, const Seen&, const FlowPlanner&)>;

  /// Instead of a pilot: says as a whole how the net is to go from now on, until it is at rest. Nothing: as before.
  using Drawer = std::function<std::optional<Course>(const Known&, const FlowPlanner&)>;

  FlowPlanner(const Setup& setup, const FlowTuning& tuning, Pilot pilot);
  FlowPlanner(const Setup& setup, const FlowTuning& tuning, Drawer drawer);
  /// Flown by @p network. @throws std::invalid_argument if it has other inputs or outputs
  FlowPlanner(const Setup& setup, const FlowTuning& tuning, const Network& network);

  void step(const Known& known);

  const Course& course() const
  {
    return course_;
  }
  Phase phase() const
  {
    return phase_;
  }
  double meetHeight() const
  {
    return setup_.wait.z();
  }
  Pose waiting() const;

  /// Of the flight that is played: where it is met, as last known, and how fast the ball is then.
  const std::optional<Crossing>& meet() const
  {
    return meet_;
  }
  const Vec3& comes() const
  {
    return comes_;
  }
  /// By how much its last throw missed the kid (missOf), as the tracker saw it.
  const std::optional<Vec2>& miss() const
  {
    return miss_;
  }
  /// What each said that it was pulled while the net was empty: what is off about it stays.
  const std::array<Vec3, kAircraft>& calm() const
  {
    return calm_;
  }
  /// Since when the ball is in the net.
  const std::optional<double>& landed() const
  {
    return landed_;
  }
  /// Whether the net and each aircraft stay within their limits until its end. Every course is asked for it before it is flown, and each ends
  /// at rest: so the one that is flown can always be flown to its end. It is about where the aircraft are sent; how well they follow is
  /// what the room between kid_least and the 2.5 m is for.
  bool safe(const Course& course) const;
  /// The action that brings the acceleration from @p before to @p after in one step, as far as it goes.
  static Action toAction(const Pose& before, const Pose& after);

private:
  Seen see(const Known& known) const;
  /// As @p action says, if the net can still be stopped then without leaving its limits. Else it does nothing and returns false.
  bool follow(double time, const Action& action);
  /// Flies what is drawn, if it is within the limits. What was flown until now is, too, and ends at rest.
  void draw(const Known& known);
  /// @p stops: what is flown brakes by itself.
  void goBack(double time, bool stops = false);
  /// Whether the rotors of each aircraft can do that.
  bool flyable(const Motion& motion) const;
  bool flyable(const Course& course) const;

  Setup                   setup_;
  FlowTuning              tuning_;
  Pilot                   pilot_;
  Drawer                  drawer_;
  double                  taut_;
  Course                  course_;
  Phase                   phase_{Phase::kWaiting};
  int                     played_{0};
  std::array<Vec3, kAircraft> calm_{Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};
  std::optional<Crossing> meet_;
  Vec3                    comes_{Vec3::Zero()};
  std::optional<Flight>   back_;           ///< its own throw, as last seen
  std::optional<Vec2>     miss_;           ///< where the last one passed the kid (missOf)
  std::optional<double>   landed_, left_;  ///< since when the ball is in the net, and since when it flies again
};

}  // namespace play_catch
