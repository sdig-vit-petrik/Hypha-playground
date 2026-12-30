// play_tosses <classical|teacher|stroke|file of a network> <first seed> <seeds> [throws] [strength] [threads] [cameras]: plays a rally for each seed and prints
// how the throws went. With a strength each rally is in another world than that of the file (worlds.h): 1 is as far off as the training goes.
// With anything for `cameras` the aircraft see each other (heights.h). The stroke is that of config/stroke.toml; a file whose name ends in .toml is another one.

#include "files.h"
#include "toss.h"
#include "worlds.h"

#include "play_catch/guide.h"

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <thread>

using namespace play_catch;

int main(int argc, char** argv)
{
  if (argc < 4) {
    std::fprintf(stderr, "usage: play_tosses <classical|teacher|stroke|file> <first seed> <seeds> [throws] [strength] [threads] [cameras]\n");
    return 2;
  }
  const std::string who = argv[1];
  const unsigned    first = std::strtoul(argv[2], nullptr, 10), seeds = std::strtoul(argv[3], nullptr, 10);
  const size_t      throws = argc > 4 ? std::strtoul(argv[4], nullptr, 10) : 10;
  const double      strength = argc > 5 ? std::strtod(argv[5], nullptr) : 0.0;

  const unsigned    workers = argc > 6 ? std::strtoul(argv[6], nullptr, 10) : std::thread::hardware_concurrency() * 4 / 5;

  const bool    drawn = who == "stroke" || who.ends_with(".toml"), learnt = !drawn && who != "classical" && who != "teacher";
  const Files   files(SOURCE_DIR, drawn ? "world_peg.toml" : "world.toml");
  const Setup&  setup = files.setup;
  const Network network = learnt ? Network::load(who) : Network({FlowPlanner::kSeen, FlowPlanner::kActions});
  std::vector<std::vector<Toss>> rallies(seeds);
  std::atomic<unsigned>          next{0};
  std::vector<std::thread>       threads;
  for (unsigned w = 0; w < std::max(1U, workers); ++w) {
    threads.emplace_back([&] {
      for (unsigned k = next++; k < seeds; k = next++) {
        const auto play = [&](auto planner) {
          Game game(setup, files.gains, std::move(planner), everything(first + k), anotherWorld(setup, first + k, strength));
          game.looks = argc > 7;
          rallies[k] = playTosses(setup, game, throws, [](size_t) {});
        };
        if (who == "classical") {
          play(CatchPlanner(setup, files.tuning));
        } else if (drawn) {
          play(FlowPlanner(setup, files.flow, FlowPlanner::Drawer(Thrower(setup, who == "stroke" ? SOURCE_DIR "/config/stroke.toml" : who))));
        } else if (learnt) {
          play(FlowPlanner(setup, files.flow, network));
        } else {
          play(FlowPlanner(setup, files.flow, Teacher(setup, files.teacher)));
        }
      }
    });
  }
  std::ranges::for_each(threads, &std::thread::join);

  std::vector<double> misses, in_net, rises;
  int                 all = 0, caught = 0, back = 0, touched = 0;
  double              kid = 9, speed = 0;
  for (const auto& rally : rallies) {
    for (const Toss& toss : rally) {
      if (!toss.thrown) {
        continue;
      }
      ++all;
      caught += toss.caught;
      touched += toss.touched;
      kid = std::min(kid, toss.nearest_kid);
      if (toss.back(setup)) {
        ++back;
        misses.push_back(toss.miss);
        in_net.push_back(toss.in_net);
        rises.push_back(toss.rise);
        speed = std::max(speed, toss.speed);
      }
    }
  }
  const auto part = [](std::vector<double>& values, double which) {
    std::ranges::sort(values);
    return values.empty() ? 0.0 : values[static_cast<size_t>(which * static_cast<double>(values.size() - 1))];
  };
  std::printf("%d throws: %d touched the net, %d came back (%.1f %%), an aircraft was touched in %d; nearest to the kid %.2f m\n", all, caught, back,
              100.0 * back / std::max(all, 1), touched, kid);
  std::printf("of those that came back: in the net %.2f s (median; 9 of 10 below %.2f), off the chest %.2f m (median), at most %.1f m/s, climbed %.2f m from the net (median)\n",
              part(in_net, 0.5), part(in_net, 0.9), part(misses, 0.5), speed, part(rises, 0.5));
  return 0;
}
