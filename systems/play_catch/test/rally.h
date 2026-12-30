#pragma once

/// @file
/// Game: all of it in one process: the kid, the ball, the three aircraft, the tracker and a planner. What flies gets nothing but
/// what the sensors say.

#include "crew.h"

#include "play_catch/ball_tracker.h"
#include "play_catch/catch_planner.h"
#include "play_catch/flow_planner.h"
#include "play_catch/kid.h"

namespace play_catch {

inline constexpr Effects everything(unsigned seed)
{
  return {.rotor_lag = true, .noise = true, .mismatch = true, .wind = true, .seed = seed};
}

/// What a planner is told every 20 ms.
inline void tell(CatchPlanner& planner, BallTracker& tracker, const Crew& crew, const Setup& setup)
{
  Vec3 hooks(0, 0, setup.aircraft.uav_hook.z());
  for (const UavState& state : crew.states) {
    hooks += state.position / kAircraft;
  }
  planner.step(crew.plant.time(), tracker.state(), tracker.crossing(planner.meetHeight()), hooks);
  if (const auto where = planner.lies()) {
    tracker.lies(*where, CatchPlanner::kLiesOff);
  }
}
inline void tell(FlowPlanner& planner, BallTracker& tracker, const Crew& crew, const Setup&)
{
  FlowPlanner::Known known{crew.plant.time(), tracker.state(), tracker.crossing(planner.meetHeight()), crew.states};
  known.pull.emplace();
  std::ranges::transform(crew.controllers, known.pull->begin(), &AircraftController::pull);
  planner.step(known);
}

template <class Planner>
class Game
{
public:
  Game(const Setup& setup, const Gains& gains, Planner flown_by, const Effects& effects) : Game(setup, gains, std::move(flown_by), effects, setup) {}

  /// What flies takes the world for the one of @p setup. It is @p world, and the kid knows its ball.
  Game(const Setup& setup, const Gains& gains, Planner flown_by, const Effects& effects, const Setup& world)
    : crew(setup, gains, effects, world), kid(world, effects.seed), tracker(setup), planner(std::move(flown_by)), setup_(setup)
  {
    crew.plant.reset(Vec3(setup.kid.at.x(), setup.kid.at.y(), setup.kid.hand_height));
  }

  /// One millisecond.
  void step()
  {
    kid.act(crew.plant);
    crew.step();
    kid.judge(crew.plant);
    ++steps_;
    if (steps_ % 5 == 0) {
      tracker.push(crew.plant.time(), crew.sensors.ballPush());
    }
    if (steps_ % 20 == 0) {
      if (looks) {
        crew.look();
      }
      if (const auto sample = crew.sensors.ranges()) {
        tracker.ranges(sample->time, sample->ranges);
      }
      tell(planner, tracker, crew, setup_);
      crew.fly(setup_, planner.course());
    }
  }

  /// Until @p throws are over.
  void play(size_t throws, double longest = 300.0)
  {
    while (kid.scores().size() < throws && crew.plant.time() < longest) {
      this->step();
    }
  }

  Crew        crew;
  Kid         kid;
  BallTracker tracker;
  Planner     planner;
  bool        looks{false};  ///< the aircraft have cameras for each other

private:
  Setup setup_;
  long  steps_{0};
};

/// The game of the classical planner.
class Rally : public Game<CatchPlanner>
{
public:
  Rally(const Setup& setup, const Gains& gains, const Tuning& tuning, const Effects& effects)
    : Game(setup, gains, CatchPlanner(setup, tuning), effects)
  {}
};

}  // namespace play_catch
