// The library that train.py plays with: whole games on all cores, flown by the weights it is given, recorded step by step.

#include "files.h"
#include "toss.h"
#include "worlds.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <exception>
#include <cstdio>
#include <random>
#include <thread>

using namespace play_catch;

namespace {

constexpr int kSteps = 160;  // at most, for one throw
constexpr int kLook = 16;    // what only the critic sees of the ball and the net
constexpr int kTruth = kLook + static_cast<int>(kGuesses);  // and of the world
constexpr int kOutcome = 7;

/// One throw as it is written down; the arrays belong to who called.
struct Record
{
  float *seen, *truth, *action, *teacher, *reward;
  float* outcome;
  int*   steps;

  Record at(size_t n) const
  {
    return {seen + n * kSteps * FlowPlanner::kSeen, truth + n * kSteps * kTruth, action + n * kSteps * FlowPlanner::kActions,
            teacher + n * kSteps * FlowPlanner::kActions, reward + n * kSteps, outcome + n * kOutcome, steps + n};
  }
};

/// The truth that helps to judge a state: the ball and the corners of the net from the middle that is commanded, and whether they touch.
void lookAt(const Plant& plant, const Vec3& middle, float* truth)
{
  const Flight ball = plant.ball();
  const auto   put = [&](const Vec3& value, double scale) {
    for (const double one : value) {
      *truth++ = static_cast<float>(std::clamp(scale * one, -5.0, 5.0));
    }
  };
  put(ball.position - middle, 1.0);
  put(ball.velocity, 0.2);
  for (int i = 0; i < kAircraft; ++i) {
    put(plant.corner(i) - middle, 1.0);
  }
  *truth = plant.touching().ball_net ? 1.0F : 0.0F;
}

/// What a throw was worth when it is over.
double worth(const Toss& toss, const Setup& setup, const float* rates)
{
  const double near = std::max(0.0, 2.55 - toss.nearest_kid);
  double       all = -rates[1] * toss.touched - 10.0 * near;
  if (!toss.caught) {
    return all - 2.0;
  }
  const double miss = std::min(toss.miss, 4.0);
  all += 5.0 * std::exp(-miss * miss / (0.35 * 0.35)) + 3.0 * std::max(0.0, 1.0 - miss / 3.0);
  all -= rates[0] * toss.in_net + (toss.speed > setup.kid.speed_most && miss < 1.0 ? 2.0 : 0.0);
  // thrown by the net, and not carried up and tipped out
  return all + rates[3] * (std::min(toss.rise, 1.0) - 0.4 * std::max(0.0, toss.from - 2.3)) * std::exp(-miss * miss);
}

}  // namespace

extern "C" {

void* pc_open(const char* source)
{
  try {
    auto* files = new Files(source);
    files->setup.kid.wait = {1.0, 1.6};  // less time is lost, and the net is still back
    return files;
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", error.what());
    return nullptr;
  }
}

void pc_close(void* files)
{
  delete static_cast<Files*>(files);
}

void pc_sizes(int* sizes)
{
  sizes[0] = FlowPlanner::kSeen;
  sizes[1] = kTruth;
  sizes[2] = FlowPlanner::kActions;
  sizes[3] = kSteps;
  sizes[4] = kOutcome;
  sizes[5] = static_cast<int>(kGuesses);
}

/// Plays @p games of @p throws each, each but every fourth in another world than that of the file (worlds.h, @p strength). An action is what the network says and a random part of @p deviation. In a part @p taught of the throws the
/// teacher flies. @p rates: what a second in the net costs, what a touched aircraft, what a changed
/// action, and what a metre is worth that the ball climbs after it has left the net, up to one.
void pc_play(const void* opened, const int* sizes, int layers, int memory, const float* weights, const float* deviation, float taught, const float* rates,
             float strength, int games, int throws, unsigned first_seed, int threads, float* seen, float* truth, float* action, float* teacher, float* reward,
             float* outcome, int* steps)
{
  const Files& files = *static_cast<const Files*>(opened);
  Network      network(std::vector<int>(sizes, sizes + layers), memory);
  std::copy_n(weights, network.weights().size(), network.weights().begin());
  const Record             all{seen, truth, action, teacher, reward, outcome, steps};
  std::atomic<int>         next{0};
  std::vector<std::thread> workers;
  for (int w = 0; w < threads; ++w) {
    workers.emplace_back([&] {
      for (int g = next++; g < games; g = next++) {
        const unsigned             seed = first_seed + static_cast<unsigned>(g);
        std::mt19937               random(seed);
        std::normal_distribution<> normal;
        Teacher                    knows(files.setup, files.teacher);
        size_t                     begun = 0;
        bool                       by_teacher = false;
        const Plant*               plant = nullptr;
        FlowPlanner::Action        before{};
        Network::Memory            remembered;
        const Setup                world = anotherWorld(files.setup, seed, g % 4 == 0 ? 0.0 : strength);
        const auto                 off = howFarOff(files.setup, world);
        std::fill_n(steps + static_cast<size_t>(g) * throws, throws, 0);
        const auto pilot = [&](const FlowPlanner::Known& known, const FlowPlanner::Seen& sees, const FlowPlanner& planner) {
          const FlowPlanner::Action right = knows(known, sees, planner);
          FlowPlanner::Action       said;
          std::ranges::copy(network(sees, remembered), said.begin());
          for (int k = 0; k < FlowPlanner::kActions; ++k) {
            said[k] = (by_teacher ? right[k] : said[k]) + deviation[k] * static_cast<float>(normal(random));
          }
          if (begun >= 1 && begun <= static_cast<size_t>(throws)) {
            const Record here = all.at(static_cast<size_t>(g) * throws + begun - 1);
            const int    n = *here.steps;
            if (n < kSteps) {
              std::ranges::copy(sees, here.seen + static_cast<ptrdiff_t>(n) * FlowPlanner::kSeen);
              float* truth_now = here.truth + static_cast<ptrdiff_t>(n) * kTruth;
              lookAt(*plant, planner.course().at(known.time).pose.middle, truth_now);
              std::ranges::transform(off, truth_now + kLook, [](double one) { return static_cast<float>(one); });
              std::ranges::copy(said, here.action + static_cast<ptrdiff_t>(n) * FlowPlanner::kActions);
              std::ranges::copy(right, here.teacher + static_cast<ptrdiff_t>(n) * FlowPlanner::kActions);
              float changed = 0, over = 0;
              for (int k = 0; k < FlowPlanner::kActions; ++k) {
                const float d = n > 0 ? said[k] - before[k] : 0.0F;
                changed += d * d;
                over += std::max(0.0F, std::abs(said[k]) - 1.0F);
              }
              here.reward[n] = -rates[2] * changed - 0.02F * over;
              ++*here.steps;
            }
          }
          before = said;
          return said;
        };
        Game<FlowPlanner> game(files.setup, files.gains, FlowPlanner(files.setup, files.flow, pilot), everything(seed), world);
        plant = &game.crew.plant;
        const std::vector<Toss> tosses = playTosses(files.setup, game, static_cast<size_t>(throws), [&](size_t number) {
          if (number != begun) {
            begun = number;
            by_teacher = std::uniform_real_distribution<float>()(random) < taught;
          }
        });
        for (int n = 0; n < throws; ++n) {
          const Record here = all.at(static_cast<size_t>(g) * throws + n);
          const Toss&  toss = tosses[n];
          if (*here.steps > 0) {
            here.reward[*here.steps - 1] += static_cast<float>(worth(toss, files.setup, rates));
          }
          const std::array<double, kOutcome> how{double(toss.caught), toss.back(files.setup) ? 1.0 : 0.0, toss.miss, toss.in_net,
                                                 double(toss.touched), toss.nearest_kid, toss.rise};
          std::ranges::transform(how, here.outcome, [](double one) { return static_cast<float>(one); });
        }
      }
    });
  }
  std::ranges::for_each(workers, &std::thread::join);
}

}  // extern "C"
