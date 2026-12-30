#pragma once

/// @file
/// A slow search of a way for the piano and those who carry it, by how safely they do. It is no planner; it shows what a planner can find.

#include "slung_load/holding.h"

#include <pthread.h>

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <vector>

namespace slung_load::lab {

/// Calls @p what for 0 to @p count - 1 on several cores. With large stacks: the matrices of a gain do not fit on the usual one of a thread.
inline void inParallel(int count, const std::function<void(int)>& what)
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
  std::array<pthread_t, 8> threads;
  for (pthread_t& thread : threads) {
    if (pthread_create(&thread, &large, run, &work) != 0) {
      throw std::runtime_error("no thread");
    }
  }
  for (pthread_t& thread : threads) {
    pthread_join(thread, nullptr);
  }
  pthread_attr_destroy(&large);
}

/// The piano somewhere, and how it is held there.
struct Carried
{
  Vec3                     position;
  double                   yaw{0};  ///< rad, against the first
  std::vector<whole::Hold> holds;   ///< the safest first
  std::vector<double>      safety;
};

struct WayAsk
{
  whole::HoldAsk                            hold;    ///< heading of the start; its position gives the height
  double                                    turn;    ///< rad, in all; may be below zero
  Eigen::Vector2d                           from, to;  ///< m, where it begins and ends, near enough
  std::function<double(const whole::Hold&)> safety;  ///< may throw std::runtime_error for a formation that nothing holds
};

struct FormationWay
{
  std::vector<whole::Hold> holds;
  std::vector<double>      safety;
  double                   worst{0}, bound{0};  ///< of all places; and what the places of the grid would allow if every formation could become every other
};

/// First over a grid of place and heading, by how safely the piano can be held there at all: of the ways whose worst place is nearly the safest, the shortest. Then the formation
/// along that way.
inline FormationWay searchWay(const Vehicle& vehicle, const WayAsk& ask)
{
  using namespace whole;
  constexpr int    kStarts = 15, kGuides = 6, kBeam = 40, kTurns = 12;
  constexpr double kCell = 0.2, kNearly = 0.85;       // m; of the safest
  constexpr double kJump = 0.20, kSame = 0.04;         // m: of an aircraft from place to place at most, and what counts as the same
  constexpr double kStep = 0.05, kStepTurn = 0.04;     // m, rad: between two places
  const Room&      room = *ask.hold.room;
  const auto       note = [](auto... what) {
    if (std::getenv("WAY") != nullptr) {
      std::fprintf(stderr, what...);
    }
  };
  const auto far = [](const Hold& a, const Hold& b) {
    double most = 0;
    for (int i = 0; i < 4; ++i) {
      most = std::max(most, (a.knot.x.uav[i].p - b.knot.x.uav[i].p).norm());
    }
    return most;
  };
  const auto sure = [&](const Hold& hold) {
    try {
      return ask.safety(hold);
    } catch (const std::runtime_error&) {
      return -1e9;
    }
  };
  const auto turned = [](double yaw) { return Eigen::AngleAxisd(yaw, Vec3::UnitZ()).toRotationMatrix(); };
  const auto at = [&](const Vec3& position, double yaw, double keep) {
    HoldAsk here = ask.hold;
    here.position = position, here.attitude = Eigen::Quaterniond(turned(yaw)) * ask.hold.attitude, here.keep = keep;
    return here;
  };

  // the grid
  std::vector<Carried>      cells;
  std::vector<Eigen::Array3i> index;
  Eigen::Vector2d           low = ask.from.cwiseMin(ask.to), high = low;
  for (const Eigen::Vector2d& corner : room.outline()) {
    high = high.cwiseMax(corner);
  }
  const Eigen::Array2i size = ((high - low) / kCell).array().ceil().cast<int>() + 1;
  for (int t = 0; t <= kTurns; ++t) {
    for (int x = 0; x < size.x(); ++x) {
      for (int y = 0; y < size.y(); ++y) {
        const Vec3 place(low.x() + x * kCell, low.y() + y * kCell, ask.hold.position.z());
        const auto here = at(place, ask.turn * t / kTurns, 0);
        if (room.gap(ask.hold.shape.shadow(here.position, here.attitude)) > 0.05) {
          cells.push_back({place, ask.turn * t / kTurns, {}, {}}), index.push_back({t, x, y});
        }
      }
    }
  }
  inParallel(static_cast<int>(cells.size()), [&](int k) {
    Carried&                             cell = cells[static_cast<size_t>(k)];
    std::vector<std::pair<double, Hold>> all;
    for (const double keep : {0.0, 0.10}) {
      for (const Hold& hold : holds(vehicle, at(cell.position, cell.yaw, keep), kStarts, 1)) {
        all.emplace_back(sure(hold), hold);
      }
    }
    std::ranges::sort(all, std::greater{}, [](const auto& each) { return each.first; });
    for (const auto& [index_, hold] : all) {
      if (index_ > 0 && cell.holds.size() < kGuides && std::ranges::none_of(cell.holds, [&](const Hold& other) { return far(hold, other) < kSame; })) {
        cell.holds.push_back(hold), cell.safety.push_back(index_);
      }
    }
  });
  const auto worth = [&](size_t k) { return cells[k].safety.empty() ? 0.0 : cells[k].safety[0]; };
  // the shortest way over cells that are at least this safe
  const auto over = [&](double least) {
    std::vector<double> length(cells.size(), 1e18);
    std::vector<int>    before(cells.size(), -1);
    std::vector<bool>   done(cells.size(), false);
    const auto          near = [&](size_t k, const Eigen::Vector2d& point) { return (cells[k].position.head<2>() - point).cwiseAbs().maxCoeff() < 0.75 * kCell; };
    for (size_t k = 0; k < cells.size(); ++k) {
      length[k] = index[k][0] == 0 && near(k, ask.from) && worth(k) >= least ? 0.0 : 1e18;
    }
    std::vector<size_t> way;
    while (true) {
      size_t now = cells.size();
      for (size_t k = 0; k < cells.size(); ++k) {
        now = !done[k] && length[k] < 1e17 && (now == cells.size() || length[k] < length[now]) ? k : now;
      }
      if (now == cells.size()) {
        return way;
      }
      done[now] = true;
      if (index[now][0] == kTurns && near(now, ask.to)) {
        for (int k = static_cast<int>(now); k >= 0; k = before[static_cast<size_t>(k)]) {
          way.push_back(static_cast<size_t>(k));
        }
        std::ranges::reverse(way);
        return way;
      }
      for (size_t k = 0; k < cells.size(); ++k) {
        if (!done[k] && worth(k) >= least && (index[k] - index[now]).abs().maxCoeff() <= 1) {
          const double by = length[now] + (cells[k].position - cells[now].position).norm() + 2.0 * std::abs(cells[k].yaw - cells[now].yaw);
          if (by < length[k]) {
            length[k] = by, before[k] = static_cast<int>(now);
          }
        }
      }
    }
  };
  FormationWay way;
  double       none = 1e3;
  for (int k = 0; k < 20; ++k) {
    const double middle = (way.bound + none) / 2;
    (over(middle).empty() ? none : way.bound) = middle;
    none = std::min(none, 40.0);
  }
  const std::vector<size_t> path = over(kNearly * way.bound);
  note("%zu cells; the best way over them is %.1f deviations from trouble at its worst\n", cells.size(), way.bound);
  if (path.empty()) {
    return way;
  }

  // the formation along it: all that got to one place, a little towards each of what is good at the next cells
  struct Node
  {
    Hold   hold;
    double safety, worst;
    int    from;
  };
  std::vector<std::vector<Node>> layers(1);
  for (size_t k = 0; k < cells[path[0]].holds.size(); ++k) {
    layers[0].push_back({cells[path[0]].holds[k], cells[path[0]].safety[k], cells[path[0]].safety[k], -1});
  }
  double yaw = cells[path[0]].yaw;
  for (size_t c = 1; c < path.size(); ++c) {
    const Carried &a = cells[path[c - 1]], &b = cells[path[c]], &after = cells[path[std::min(c + 1, path.size() - 1)]];
    const int      steps = std::max({static_cast<int>(std::ceil((b.position - a.position).norm() / kStep)), static_cast<int>(std::ceil(std::abs(b.yaw - a.yaw) / kStepTurn)), 1});
    for (int step = 1; step <= steps; ++step) {
      const double part = static_cast<double>(step) / steps, next_yaw = a.yaw + part * (b.yaw - a.yaw);
      const auto   here = at(a.position + part * (b.position - a.position), next_yaw, 0);
      std::vector<Eigen::Matrix<double, 3, 4>> guides;
      for (const Carried* cell : {&b, &after}) {
        for (const Hold& hold : cell->holds) {
          guides.emplace_back(turned(next_yaw - cell->yaw) * hold.pulls);
        }
      }
      const std::vector<Node>& before = layers.back();
      const size_t             ways = guides.size() + 1;
      std::vector<Node>        next(before.size() * ways, Node{{}, -1e9, -1e9, -1});
      inParallel(static_cast<int>(next.size()), [&](int k) {
        const Node&                       from = before[static_cast<size_t>(k) / ways];
        const size_t                      guide = static_cast<size_t>(k) % ways;
        const Eigen::Matrix<double, 3, 4> slid = turned(next_yaw - yaw) * from.hold.pulls;
        for (const double towards : guide == 0 ? std::vector{0.0} : std::vector{0.4, 0.15}) {
          const Eigen::Matrix<double, 3, 4> pulls = guide == 0 ? slid : Eigen::Matrix<double, 3, 4>((1 - towards) * slid + towards * guides[guide - 1]);
          if (const auto hold = holdNear(vehicle, here, pulls); hold && far(*hold, from.hold) < kJump) {
            const double is = sure(*hold);
            next[static_cast<size_t>(k)] = {*hold, is, std::min(is, from.worst), k / static_cast<int>(ways)};
            break;
          }
        }
      });
      std::ranges::sort(next, [](const Node& one, const Node& other) { return std::pair(one.worst, one.safety) > std::pair(other.worst, other.safety); });
      std::vector<Node> kept;
      for (const Node& node : next) {
        if (kept.size() < kBeam && node.worst > 0 && std::ranges::none_of(kept, [&](const Node& other) { return far(node.hold, other.hold) < kSame; })) {
          kept.push_back(node);
        }
      }
      yaw = next_yaw;
      if (step == steps) {
        note("at %5.2f %5.2f turned %4.0f: the safest there is %4.1f; %2zu get there, worst on the way %4.1f\n", b.position.x(), b.position.y(), b.yaw * 57.3, b.safety[0], kept.size(),
             kept.empty() ? 0.0 : kept[0].worst);
      }
      if (kept.empty()) {
        return way;
      }
      layers.push_back(std::move(kept));
    }
  }
  way.worst = layers.back()[0].worst;
  int k = 0;
  for (size_t n = layers.size(); n-- > 0;) {
    const Node& node = layers[n][static_cast<size_t>(k)];
    way.holds.push_back(node.hold), way.safety.push_back(node.safety);
    k = node.from;
  }
  std::ranges::reverse(way.holds), std::ranges::reverse(way.safety);
  return way;
}

}  // namespace slung_load::lab
