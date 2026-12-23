#pragma once

/// @file
/// Rally: the whole game in one process: the kid, the ball, the three aircraft, the tracker and the planner. What flies gets
/// nothing but what the sensors say.

#include "crew.h"

#include "play_catch/ball_tracker.h"
#include "play_catch/catch_planner.h"
#include "play_catch/kid.h"

namespace play_catch {

inline constexpr Effects everything(unsigned seed)
{
  return {.rotor_lag = true, .noise = true, .mismatch = true, .wind = true, .seed = seed};
}

class Rally
{
public:
  Rally(const Setup& setup, const Gains& gains, const Tuning& tuning, const Effects& effects)
    : crew(setup, gains, effects), kid(setup, effects.seed), tracker(setup), planner(setup, tuning), setup_(setup)
  {
    crew.plant.reset(Vec3(setup.kid.at.x(), setup.kid.at.y(), setup.kid.hand_height));
  }

  /// One millisecond.
  void step()
  {
    kid.act(crew.plant);
    crew.step();
    kid.judge(crew.plant);
    const double now = crew.plant.time();
    ++steps_;
    if (steps_ % 5 == 0) {
      tracker.push(now, crew.sensors.ballPush());
    }
    if (steps_ % 20 == 0) {
      if (const auto sample = crew.sensors.ranges()) {
        tracker.ranges(sample->time, sample->ranges);
      }
      Vec3 hooks = setup_.aircraft.uav_hook;
      for (const UavState& state : crew.states) {
        hooks += state.position / kAircraft;
      }
      planner.step(now, tracker.state(), tracker.crossing(planner.meetHeight()), hooks);
      if (const auto where = planner.lies()) {
        tracker.lies(*where, CatchPlanner::kLiesOff);
      }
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

  Crew         crew;
  Kid          kid;
  BallTracker  tracker;
  CatchPlanner planner;

private:
  Setup setup_;
  long  steps_{0};
};

}  // namespace play_catch
