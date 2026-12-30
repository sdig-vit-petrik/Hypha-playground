// explore_throws <file of a stroke> <first seed> <seeds> <throws> <strength> <push, m/s> <file>: throws that are pushed at random, on top of what the
// guide of the file does, if it has one. Written down for fit_guide.py: what the guide saw at each of its steps, the push, and where the ball went.

#include "files.h"
#include "toss.h"
#include "worlds.h"

#include "play_catch/guide.h"

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <random>
#include <thread>

using namespace play_catch;

namespace {

constexpr std::array kSteps{0.02, 0.15, 0.30, 0.45, 0.60, 0.72};  // s after the meeting: when the guide is asked
constexpr int        kStepSize = Guide::kSeen + 2;                // what it saw, and by how much the push was changed then
constexpr int        kHow = 4;                                    // too far, too far to the left, touched, whether that is known

using Row = std::array<float, kSteps.size() * kStepSize + kHow>;

/// Where a ball that has left the net comes down through the height of the kid's chest.
Vec2 missAt(const Setup& world, Flight ball)
{
  constexpr double kStep = 0.005;
  for (int k = 0; k < 400 && (ball.velocity.z() > 0 || ball.position.z() > world.kid.chest_height); ++k) {
    ball.fly(world, kStep);
  }
  return ball.position.head<2>() - world.kid.at;
}

std::vector<Row> explore(const Files& files, const std::string& stroke, unsigned seed, size_t throws, double strength, double spread)
{
  Row nothing;
  nothing.fill(std::nanf(""));
  nothing[nothing.size() - 1] = 0;
  std::vector<Row>           rows(throws, nothing);
  std::mt19937               random(seed);
  std::normal_distribution<> normal;
  const Setup                world = anotherWorld(files.setup, seed, strength);
  const auto                 steps = Guide::load(stroke);
  Guide                      guide(files.setup, steps);
  size_t                     begun = 0, next = 0;
  std::optional<double>      met_at;
  std::vector<Vec2>          ahead(throws, Vec2(1, 0));

  const auto push = [&](double since, const FlowPlanner::Known& known, const FlowPlanner& planner, const Crossing& met, const Vec2& before) {
    if (met_at != met.time) {
      met_at = met.time;
      next = 0;
      guide.begin(planner, met);
    }
    Vec2 now = before;
    if (next < kSteps.size() && since >= kSteps[next]) {
      const Guide::Seen seen = Guide::see(files.setup, known, planner, met, before);
      now = guide(since, known, planner, met, before) + spread * Vec2(normal(random), normal(random));
      if (begun >= 1 && begun <= throws) {
        float* row = &rows[begun - 1][next * kStepSize];
        std::ranges::transform(seen, row, [](double one) { return static_cast<float>(one); });
        row[Guide::kSeen] = static_cast<float>((now - before).x());
        row[Guide::kSeen + 1] = static_cast<float>((now - before).y());
        ahead[begun - 1] = (files.setup.kid.at - met.place).normalized();
      }
      ++next;
    }
    return now;
  };
  Game<FlowPlanner> game(files.setup, files.gains,
                         FlowPlanner(files.setup, files.flow, FlowPlanner::Drawer(Thrower(files.setup, Stroke::load(stroke), Thrower::Pusher(push)))),
                         everything(seed), world);
  std::optional<double> left;
  const auto            tosses = playTosses(files.setup, game, throws, [&](size_t number) {
    if (number != begun) {
      begun = number;
      left.reset();
    }
    const Plant& plant = game.crew.plant;
    if (plant.touching().ball_net && !game.kid.hasBall()) {
      left = plant.time();
    } else if (left && plant.time() > *left + 0.05 && begun >= 1 && begun <= throws) {
      left.reset();
      const Vec2 miss = missAt(world, plant.ball()), to = ahead[begun - 1];
      float*     how = &rows[begun - 1][kSteps.size() * kStepSize];
      how[0] = static_cast<float>(miss.dot(to));
      how[1] = static_cast<float>(miss.dot(Vec2(-to.y(), to.x())));
      how[3] = 1;
    }
  });
  for (size_t k = 0; k < throws; ++k) {
    rows[k][kSteps.size() * kStepSize + 2] = tosses[k].touched;
  }
  return rows;
}

}  // namespace

int main(int argc, char** argv)
{
  if (argc < 8) {
    std::fprintf(stderr, "usage: explore_throws <file of a stroke> <first seed> <seeds> <throws> <strength> <push, m/s> <file> [threads]\n");
    return 2;
  }
  const unsigned first = std::strtoul(argv[2], nullptr, 10), seeds = std::strtoul(argv[3], nullptr, 10);
  const size_t   throws = std::strtoul(argv[4], nullptr, 10);
  const double   strength = std::strtod(argv[5], nullptr), spread = std::strtod(argv[6], nullptr);
  const unsigned workers = argc > 8 ? std::strtoul(argv[8], nullptr, 10) : std::thread::hardware_concurrency() * 4 / 5;
  const Files    files(SOURCE_DIR, "world_peg.toml");

  std::vector<std::vector<Row>> rallies(seeds);
  std::atomic<unsigned>         next{0};
  std::vector<std::thread>      threads;
  for (unsigned w = 0; w < std::max(1U, workers); ++w) {
    threads.emplace_back([&] {
      for (unsigned k = next++; k < seeds; k = next++) {
        rallies[k] = explore(files, argv[1], first + k, throws, strength, spread);
      }
    });
  }
  std::ranges::for_each(threads, &std::thread::join);

  std::FILE* file = std::fopen(argv[7], "wb");
  if (file == nullptr) {
    std::perror(argv[7]);
    return 1;
  }
  const std::array<int, 4> head{static_cast<int>(seeds), static_cast<int>(throws), static_cast<int>(kSteps.size()), Guide::kSeen};
  std::fwrite(head.data(), sizeof(int), head.size(), file);
  for (const auto& rally : rallies) {
    std::fwrite(rally.data(), sizeof(Row), rally.size(), file);
  }
  return std::fclose(file) == 0 ? 0 : 1;
}
