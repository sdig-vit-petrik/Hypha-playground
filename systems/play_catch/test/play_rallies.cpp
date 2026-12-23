// play_rallies <first seed> <seeds> [throws]: plays a rally for each seed and prints what became of the throws.

#include "rally.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <future>
#include <thread>
#include <vector>

using namespace play_catch;

int main(int argc, char** argv)
{
  if (argc < 3) {
    std::fprintf(stderr, "usage: play_rallies <first seed> <seeds> [throws]\n");
    return 2;
  }
  const unsigned first = std::strtoul(argv[1], nullptr, 10), seeds = std::strtoul(argv[2], nullptr, 10);
  const size_t   throws = argc > 3 ? std::strtoul(argv[3], nullptr, 10) : 10;
  const Setup    setup = Setup::load(WORLD_FILE);
  const Gains    gains = Gains::load(FLIGHT_FILE);
  const Tuning   tuning = Tuning::load(FLIGHT_FILE);

  const unsigned                               at_once = std::max(1U, std::thread::hardware_concurrency() * 2 / 3);
  std::vector<std::future<std::vector<Score>>> rallies(seeds);
  int                                          good = 0, caught = 0, all = 0, crashes = 0;
  double                                       kid = 1e9, other = 1e9, speed = 0;
  for (unsigned from = 0; from < seeds; from += at_once) {
    const unsigned until = std::min(seeds, from + at_once);
    for (unsigned k = from; k < until; ++k) {
      rallies[k] = std::async(std::launch::async, [&, k] {
        Rally rally(setup, gains, tuning, everything(first + k));
        rally.play(throws);
        return rally.kid.scores();
      });
    }
    for (unsigned k = from; k < until; ++k) {
      std::printf("seed %3u:", first + k);
      for (const Score& s : rallies[k].get()) {
        std::printf(" %s", s.returned ? "good" : s.caught ? "MISS" : "DROP");
        if (s.caught) {
          std::printf(" %2.0f cm", 100 * std::min(s.miss, 9.99));
        }
        std::printf("%s", s.crash ? " CRASH" : "");
        ++all;
        good += s.returned;
        caught += s.caught;
        crashes += s.crash;
        kid = std::min(kid, s.nearest_kid);
        other = std::min(other, s.nearest_other);
        speed = std::max(speed, s.returned ? s.speed : 0.0);
      }
      std::printf("\n");
      std::fflush(stdout);
    }
  }
  std::printf("%d of %d caught, %d came back, %d with a crash; nearest to the kid %.2f m, to each other %.2f m; fastest %.1f m/s\n", caught, all,
              good, crashes, kid, other, speed);
  return 0;
}
