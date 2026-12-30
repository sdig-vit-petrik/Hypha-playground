#include "slung_load/route.h"

#include <pthread.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <map>
#include <queue>
#include <stdexcept>
#include <thread>

namespace slung_load::whole {

namespace {

constexpr double kCell = 0.2, kTurn = 7.5 * std::numbers::pi / 180;  // m, rad: of the grid
constexpr double kRadian = 1.5;                                       // m, that a radian counts for: about what the aircraft are away
constexpr double kSpare = 2.0;                                        // deviations over the limit, at which a formation no longer looks for better

double farthest(const Hold& a, const Hold& b)
{
  double most = 0;
  for (int i = 0; i < 4; ++i) {
    most = std::max(most, (a.knot.x.uav[i].p - b.knot.x.uav[i].p).norm());
  }
  return most;
}

Eigen::Matrix3d turned(double yaw)
{
  return Eigen::AngleAxisd(yaw, Vec3::UnitZ()).toRotationMatrix();
}

using Cell = std::array<int, 3>;  // x, y, yaw

/// How far it is to the goal for the load alone, from every cell where it has some room.
class Alone
{
public:
  Alone(const RouteAsk& ask, const std::function<FloorPose(const Cell&)>& pose, const std::function<bool(const Cell&)>& arrived)
  {
    // every cell that can be reached from the start; then back from the goals
    std::vector<Cell> found{{0, 0, 0}};
    far_[found[0]] = 1e18;
    for (size_t k = 0; k < found.size(); ++k) {
      around(found[k], [&](const Cell& next, double) {
        if (!far_.contains(next) && free(ask, pose(next))) {
          far_[next] = 1e18, found.push_back(next);
        }
      });
    }
    using Item = std::pair<double, Cell>;
    std::priority_queue<Item, std::vector<Item>, std::greater<>> open;
    for (const Cell& cell : found) {
      if (arrived(cell)) {
        far_[cell] = 0, open.emplace(0.0, cell);
      }
    }
    while (!open.empty()) {
      const auto [length, cell] = open.top();
      open.pop();
      if (length > far_[cell]) {
        continue;
      }
      around(cell, [&](const Cell& next, double by) {
        if (const auto at = far_.find(next); at != far_.end() && length + by < at->second) {
          at->second = length + by, open.emplace(length + by, next);
        }
      });
    }
  }
  /// Infinite where it cannot be or cannot go on.
  double from(const Cell& cell) const
  {
    const auto at = far_.find(cell);
    return at == far_.end() || at->second > 1e17 ? std::numeric_limits<double>::infinity() : at->second;
  }
  static void around(const Cell& cell, const std::function<void(const Cell&, double)>& visit)
  {
    for (int x = -1; x <= 1; ++x) {
      for (int y = -1; y <= 1; ++y) {
        for (int t = -1; t <= 1; ++t) {
          if (x != 0 || y != 0 || t != 0) {
            visit({cell[0] + x, cell[1] + y, cell[2] + t}, kCell * std::hypot(x, y) + kRadian * kTurn * std::abs(t));
          }
        }
      }
    }
  }

private:
  static bool free(const RouteAsk& ask, const FloorPose& pose)
  {
    constexpr double kLeast = 0.10;  // m
    const HoldAsk    at = askAt(ask.hold, pose);
    return std::abs(pose.yaw) < 1.01 * std::numbers::pi && ask.hold.room->gap(ask.hold.shape.shadow(at.position, at.attitude)) > kLeast;
  }

  std::map<Cell, double> far_;
};

}  // namespace

void inParallel(int count, const std::function<void(int)>& what)
{
  struct Work
  {
    std::atomic<int>                 next{0};
    int                              count;
    const std::function<void(int)>* what;
  } work{.count = count, .what = &what};
  const auto run = [](void* given) -> void* {
    auto& w = *static_cast<Work*>(given);
    for (int k = w.next++; k < w.count; k = w.next++) {
      (*w.what)(k);
    }
    return nullptr;
  };
  pthread_attr_t large;
  pthread_attr_init(&large);
  pthread_attr_setstacksize(&large, 64u << 20);
  std::vector<pthread_t> threads;
  const int              most = std::min(count, static_cast<int>(std::max(1u, std::thread::hardware_concurrency())));
  for (int k = 0; k < most; ++k) {
    if (pthread_t thread; pthread_create(&thread, &large, run, &work) == 0) {
      threads.push_back(thread);
    }
  }
  pthread_attr_destroy(&large);
  for (pthread_t& thread : threads) {
    pthread_join(thread, nullptr);
  }
  if (threads.empty() && count > 0) {
    throw std::runtime_error("no thread could be started");
  }
}

HoldAsk askAt(const HoldAsk& ask, const FloorPose& pose)
{
  HoldAsk here = ask;
  here.position.head<2>() = pose.position;
  here.attitude = Eigen::Quaterniond(Eigen::AngleAxisd(pose.yaw, Vec3::UnitZ())) * ask.attitude;
  return here;
}

std::vector<Stopover> slide(const Vehicle& vehicle, const HoldAsk& ask, const Stopover& from, const FloorPose& to, const SwayOf& sway, double safe)
{
  constexpr double kPart = 0.10, kPartTurn = 4.0 * std::numbers::pi / 180, kJump = 0.30, kReach = 0.12;  // m, rad, m, m: of a part, and of an aircraft in it: at most, and to settle
  const double     way = (to.position - from.pose.position).norm(), turn = to.yaw - from.pose.yaw;
  const int        parts = std::max(1, static_cast<int>(std::ceil(std::max(way / kPart, std::abs(turn) / kPartTurn) - 1e-9)));
  std::vector<Stopover> all;
  Stopover              last = from;
  for (int k = 1; k <= parts; ++k) {
    const double    part = static_cast<double>(k) / parts;
    const FloorPose pose{from.pose.position + part * (to.position - from.pose.position), from.pose.yaw + part * turn};
    const HoldAsk   here = askAt(ask, pose);
    auto            now = judged(vehicle, here, restingNear(vehicle, here, turned(pose.yaw - last.pose.yaw) * last.held.hold.pulls), sway);
    if (!now) {
      return {};
    }
    if (now->safety.index < safe + kSpare) {
      now = safest(vehicle, here, *now, sway, 4, kReach, safe + kSpare);
    }
    if (now->safety.index < safe || farthest(now->hold, last.held.hold) > kJump) {
      return {};
    }
    all.push_back(last = {pose, *now});
  }
  return all;
}

Route findRoute(const Vehicle& vehicle, const RouteAsk& ask)
{
  constexpr int    kStarts = 24, kAtOnce = 8, kKinds = 3;  // of formations at one cell
  constexpr double kSame = 0.15, kGreedy = 1.5;             // m: formations nearer than this are one; how much more the rest of the way counts
  if (!ask.hold.room) {
    throw std::invalid_argument("findRoute: a hall needs none");
  }
  struct State
  {
    Stopover              at;
    Cell                  cell;
    double                length;
    int                   from;
    std::vector<Stopover> way;
  };
  struct Step
  {
    double rank;
    int    from;
    Cell   to;
    double length;
    bool   operator<(const Step& other) const { return std::tie(other.rank, other.from, other.to) < std::tie(rank, from, to); }  // the least on top
  };
  const auto pose = [&](const Cell& c) { return FloorPose{ask.start.position + kCell * Eigen::Vector2d(c[0], c[1]), ask.start.yaw + kTurn * c[2]}; };
  const auto arrived = [&](const Cell& c) {
    const FloorPose p = pose(c);
    return (p.position - ask.goal.position).cwiseAbs().maxCoeff() <= kCell / 2 + 1e-9 && std::abs(p.yaw - ask.goal.yaw) <= kTurn / 2 + 1e-9;
  };
  Route       route;
  const Alone alone(ask, pose, arrived);
  if (std::isinf(alone.from({0, 0, 0}))) {
    route.why = "blocked";
    return route;
  }

  std::vector<State>               states;
  std::map<Cell, std::vector<int>> at;
  std::priority_queue<Step>        open;
  const auto                       arrive = [&](State state) {
    auto& others = at[state.cell];
    if (others.size() >= kKinds || std::ranges::any_of(others, [&](int k) { return farthest(states[static_cast<size_t>(k)].at.held.hold, state.at.held.hold) < kSame; })) {
      return;
    }
    const int k = static_cast<int>(states.size());
    others.push_back(k);
    Alone::around(state.cell, [&](const Cell& next, double by) {
      if (const double rest = alone.from(next); std::isfinite(rest)) {
        open.push({state.length + by + kGreedy * rest, k, next, state.length + by});
      }
    });
    states.push_back(std::move(state));
  };

  // the start, with all formations that are found there
  const HoldAsk                    begin = askAt(ask.hold, ask.start);
  std::vector<std::vector<Held>>   tried(kStarts);
  inParallel(kStarts, [&](int k) {
    for (const Hold& hold : holds(vehicle, begin, 3, ask.seed + static_cast<unsigned>(k))) {
      if (const auto now = judged(vehicle, begin, hold, ask.sway)) {
        tried[static_cast<size_t>(k)].push_back(safest(vehicle, begin, *now, ask.sway, 8, 0.4, ask.safe + kSpare));
      }
    }
  });
  std::vector<Held> starts;
  for (const auto& each : tried) {
    std::ranges::copy_if(each, std::back_inserter(starts), [&](const Held& held) { return held.safety.index >= ask.safe; });
  }
  std::ranges::stable_sort(starts, std::greater{}, [](const Held& held) { return held.safety.index; });
  for (const Held& held : starts) {
    arrive({{ask.start, held}, {0, 0, 0}, 0.0, -1, {}});
  }
  if (states.empty()) {
    route.why = "start";
    return route;
  }

  while (!open.empty() && route.steps < ask.budget) {
    std::vector<Step> steps;
    while (!open.empty() && steps.size() < kAtOnce) {
      const Step step = open.top();
      open.pop();
      if (const auto there = at.find(step.to); there == at.end() || there->second.size() < kKinds) {
        steps.push_back(step);
      }
    }
    std::vector<std::vector<Stopover>> ways(steps.size());
    inParallel(static_cast<int>(steps.size()), [&](int k) {
      const Step& step = steps[static_cast<size_t>(k)];
      ways[static_cast<size_t>(k)] = slide(vehicle, ask.hold, states[static_cast<size_t>(step.from)].at, pose(step.to), ask.sway, ask.safe);
    });
    route.steps += static_cast<int>(steps.size());
    for (size_t k = 0; k < steps.size(); ++k) {
      if (ways[k].empty()) {
        continue;
      }
      const Stopover end = ways[k].back();
      if (!arrived(steps[k].to)) {
        arrive({end, steps[k].to, steps[k].length, steps[k].from, std::move(ways[k])});
        continue;
      }
      std::vector<std::vector<Stopover>> back{std::move(ways[k])};
      for (int s = steps[k].from; s >= 0; s = states[static_cast<size_t>(s)].from) {
        const State& state = states[static_cast<size_t>(s)];
        back.push_back(state.from < 0 ? std::vector{state.at} : state.way);
      }
      for (auto part = back.rbegin(); part != back.rend(); ++part) {
        std::ranges::copy(*part, std::back_inserter(route.stops));
      }
      route.worst = std::ranges::min(route.stops, {}, [](const Stopover& stop) { return stop.held.safety.index; }).held.safety.index;
      return route;
    }
  }
  route.why = open.empty() ? "blocked" : "budget";
  return route;
}

Route smoothed(const Vehicle& vehicle, const RouteAsk& ask, Route route, int passes)
{
  auto&     stops = route.stops;
  const int inner = static_cast<int>(stops.size()) - 2;
  for (int pass = 0; pass < 2 * passes && inner > 0; ++pass) {  // every other stop, so that its neighbours stay meanwhile
    inParallel((inner + 1 - pass % 2) / 2, [&](int k) {
      const auto      n = static_cast<size_t>(1 + pass % 2 + 2 * k);
      const Stopover &before = stops[n - 1], &after = stops[n + 1];
      Stopover&       stop = stops[n];
      const double    yaw = (before.pose.yaw + after.pose.yaw) / 2;
      // most of the way there, or less if that is not safe
      for (const double part : {0.7, 0.2}) {
        const FloorPose pose{stop.pose.position + part * ((before.pose.position + after.pose.position) / 2 - stop.pose.position), stop.pose.yaw + part * (yaw - stop.pose.yaw)};
        const auto      pulls = [&](const Stopover& of) -> Eigen::Matrix<double, 3, 4> { return turned(pose.yaw - of.pose.yaw) * of.held.hold.pulls; };
        const HoldAsk   here = askAt(ask.hold, pose);
        const auto      held = judged(vehicle, here, restingNear(vehicle, here, (1 - part) * pulls(stop) + part / 2 * (pulls(before) + pulls(after))), ask.sway);
        if (held && held->safety.index >= std::min(ask.safe + 0.02, stop.held.safety.index)) {
          stop = {pose, *held};
          break;
        }
      }
    });
  }
  if (!stops.empty()) {
    route.worst = std::ranges::min(stops, {}, [](const Stopover& stop) { return stop.held.safety.index; }).held.safety.index;
  }
  return route;
}

}  // namespace slung_load::whole
