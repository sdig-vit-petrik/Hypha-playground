// search_motion <generations> <population> <seeds> <first seed> [weight of a second in the net] [climb that is wanted, m]: searches the values of the teacher by the
// cross-entropy method and prints them, as teacher.toml has them, after each generation.

#include "files.h"
#include "toss.h"

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <thread>

using namespace play_catch;

namespace {

double cost(const Setup& setup, const Toss& toss, double second, double climb)
{
  const double near = std::max(0.0, 2.56 - toss.nearest_kid);
  return std::pow(std::min(toss.miss, 1.5), 2) + std::clamp(toss.miss - 1.5, 0.0, 3.0) + 1.0 * toss.touched + 2 * near + 50 * near * near +
         second * (toss.caught ? toss.in_net : 2.0) + 1.5 * std::max(0.0, climb - toss.rise) + (climb > 0 ? 0.4 * std::max(0.0, toss.from - 2.3) : 0.0) +
         std::max(0.0, toss.speed - (setup.kid.speed_most - 0.4));
}

}  // namespace

int main(int argc, char** argv)
{
  if (argc < 5) {
    std::fprintf(stderr, "usage: search_motion <generations> <population> <seeds> <first seed> [weight of a second in the net] [climb that is wanted, m]\n");
    return 2;
  }
  const int    generations = std::atoi(argv[1]), population = std::atoi(argv[2]), seeds = std::atoi(argv[3]), first = std::atoi(argv[4]);
  const double second = argc > 5 ? std::atof(argv[5]) : 0.3, climb = argc > 6 ? std::atof(argv[6]) : 0.0;
  Files        files(SOURCE_DIR);
  files.setup.kid.wait = {0.5, 0.5};  // no time is lost

  Teacher::Values mean = files.teacher, spread;
  std::ranges::transform(Teacher::kValues, spread.begin(), [](const auto& value) { return 0.6 * value.spread; });
  std::mt19937               random(static_cast<unsigned>(first));
  std::normal_distribution<> normal;
  for (int g = 0; g < generations; ++g) {
    std::vector<Teacher::Values> tried(population, mean);
    for (int a = 1; a < population; ++a) {
      for (size_t k = 0; k < Teacher::kCount; ++k) {
        tried[a][k] += spread[k] * normal(random);
      }
    }
    std::vector<Toss>        tosses(population * seeds);
    std::atomic<int>         next{0};
    std::vector<std::thread> threads;
    for (unsigned w = 0; w < std::max(1U, std::thread::hardware_concurrency() * 4 / 5); ++w) {
      threads.emplace_back([&] {
        for (int j = next++; j < population * seeds; j = next++) {
          const Teacher     teacher(files.setup, tried[j / seeds]);
          Game<FlowPlanner> game(files.setup, files.gains, FlowPlanner(files.setup, files.flow, teacher), everything(first + g * seeds + j % seeds));
          tosses[j] = playTosses(files.setup, game, 1, [](size_t) {})[0];
        }
      });
    }
    std::ranges::for_each(threads, &std::thread::join);

    std::vector<std::pair<double, int>> order;
    for (int a = 0; a < population; ++a) {
      double all = 0;
      for (int s = 0; s < seeds; ++s) {
        all += cost(files.setup, tosses[a * seeds + s], second, climb) / seeds;
      }
      order.emplace_back(all, a);
    }
    double miss = 0, in_net = 0, rise = 0, from = 0, speed = 0, kid = 9;
    int    back = 0, touched = 0;
    for (int s = 0; s < seeds; ++s) {
      const Toss& toss = tosses[s];
      miss += std::min(toss.miss, 5.0) / seeds;
      in_net += toss.in_net / seeds;
      rise += toss.rise / seeds;
      from += toss.from / seeds;
      speed += toss.speed / seeds;
      kid = std::min(kid, toss.nearest_kid);
      back += toss.back(files.setup);
      touched += toss.touched;
    }
    std::printf("# generation %d, its mean: cost %.2f, %d of %d back, %d touched, miss %.2f m, in the net %.2f s, climbs %.2f m from %.2f m, comes at %.1f m/s, nearest to the kid %.2f m\n", g,
                order[0].first, back, seeds, touched, miss, in_net, rise, from, speed, kid);
    std::ranges::sort(order);
    const int best = std::max(5, population / 6);
    for (size_t k = 0; k < Teacher::kCount; ++k) {
      double middle = 0, square = 0;
      for (int e = 0; e < best; ++e) {
        middle += tried[order[e].second][k] / best;
      }
      for (int e = 0; e < best; ++e) {
        square += std::pow(tried[order[e].second][k] - middle, 2) / best;
      }
      mean[k] = 0.3 * mean[k] + 0.7 * middle;
      spread[k] = std::max(0.35 * spread[k] + 0.65 * std::sqrt(square), 0.06 * Teacher::kValues[k].spread);
      std::printf("%s = %.3f\n", Teacher::kValues[k].name, mean[k]);
    }
    std::fflush(stdout);
  }
  return 0;
}
