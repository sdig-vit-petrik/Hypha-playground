#pragma once

/// @file
/// Tosses: plays a game with a FlowPlanner and says of each throw how it went, by the truth.

#include "../test/rally.h"

namespace play_catch {

struct Toss
{
  bool   thrown{false};
  bool   caught{false};     ///< it came into the net
  double miss{9.0};         ///< how near the ball came to the kid's chest after it was in the net, m
  double speed{0.0};        ///< there, m/s
  double in_net{0.0};       ///< s, from its first touch to its last
  double rise{0.0};         ///< how far the ball climbed after it had left the net, m: a ball that is thrown climbs, one that is tipped out does not
  double from{0.0};         ///< how high it left the net, m
  double nearest_kid{9.0};  ///< m
  bool   touched{false};    ///< something touched an aircraft, from this throw to the next

  bool back(const Setup& setup) const
  {
    return caught && miss < setup.kid.arms && speed <= setup.kid.speed_most;
  }
};

/// Plays @p throws and a second more. @p each is called with every step of a millisecond.
template <class Planner, class Each>
std::vector<Toss> playTosses(const Setup& setup, Game<Planner>& game, size_t throws, Each&& each)
{
  std::vector<Toss> tosses(throws);
  size_t            begun = 0;
  bool              had = true, ground = false;
  double            first = 0, last = 0, over = 1e9;
  const double      longest = 20.0 * static_cast<double>(throws);
  while (game.crew.plant.time() < std::min(over + 1.0, longest)) {
    game.step();
    const double now = game.crew.plant.time();
    const bool   has = game.kid.hasBall();
    if (had && !has) {
      ++begun;
      if (begun > throws) {
        break;
      }
      tosses[begun - 1].thrown = true;
      first = last = 0;
      ground = false;
    }
    had = has;
    if (begun > 0) {
      Toss&        toss = tosses[begun - 1];
      const Touch  touch = game.crew.plant.touching();
      const Flight ball = game.crew.plant.ball();
      toss.touched |= touch.aircraft;
      for (int i = 0; i < kAircraft; ++i) {
        toss.nearest_kid = std::min(toss.nearest_kid, (game.crew.plant.aircraft(i).position.template head<2>() - setup.kid.at).norm());
      }
      if (!has) {
        ground |= touch.ball_ground;
        if (touch.ball_net && !ground) {
          first = first > 0 ? first : now;
          last = now;
          toss.caught = true;
          toss.miss = 9.0;
          toss.in_net = last - first;
          toss.rise = 0.0;
          toss.from = ball.position.z();
        } else if (last > 0 && !ground) {
          toss.rise = std::max(toss.rise, ball.position.z() - toss.from);
        }
        const double miss = (ball.position - setup.kid.chest()).norm();
        if (last > 0 && !ground && now > last + 0.04 && miss < toss.miss) {
          toss.miss = miss;
          toss.speed = ball.velocity.norm();
        }
      } else if (begun == throws && over > 1e8) {
        over = now;
      }
    }
    each(begun);
  }
  return tosses;
}

}  // namespace play_catch
