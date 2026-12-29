#pragma once

/// @file
/// The bench: flies a Law through a scenario with a seed and scores it from the truth. Every law sees the same worlds.

#include "../test/flight.h"
#include "law.h"

#include <chrono>
#include <functional>
#include <memory>
#include <string>

namespace slung_load::lab {

struct Scenario
{
  std::string                            name;
  std::string                            flight{"loop"};  ///< loop, back or hover
  std::function<void(test::Conditions&)> happens{[](test::Conditions&) {}};
  double                                 wire{0.005};     ///< s, that what is heard of others is old
};

inline const std::vector<Scenario>& scenarios()
{
  using test::Conditions;
  const auto wind = [](double mean) { return [=](Conditions& c) { c.effects.wind_mean = mean; }; };
  const auto mass = [](double off) { return [=](Conditions& c) { c.effects.mass_off = off; }; };
  const auto lift = [](double push) { return [=](Conditions& c) { c.effects.push = Spell{2.0, 2.4, Vec3(0, 0, push)}; }; };
  const auto mismatch = [](double times) {
    return [=](Conditions& c) {
      Effects& e = c.effects;
      e.stiffness_most = 1 + times * (e.stiffness_most - 1);
      e.length_off *= times, e.mass_off *= times, e.thrust_off *= times;
    };
  };
  const auto knock = [](double n) { return [=](Conditions& c) { c.effects.knock = Spell{2.0, 2.3, n * Vec3(-0.6, -0.6, -0.53)}; }; };
  static const std::vector<Scenario> all{
    {"loop"},
    {"back", "back"},
    {"hover", "hover"},
    {"loop_wire20", "loop", [](Conditions&) {}, 0.020},
    {"loop_wind6", "loop", wind(6)},
    {"loop_wind9", "loop", wind(9)},
    {"loop_wind12", "loop", wind(12)},
    {"loop_mass40", "loop", mass(0.4)},
    {"loop_mass60", "loop", mass(0.6)},
    {"loop_mismatch3", "loop", mismatch(3)},
    {"hover_lift35", "hover", lift(35)},
    {"hover_lift50", "hover", lift(50)},
    {"hover_lift70", "hover", lift(70)},
    {"hover_knock40", "hover", knock(40)},
    {"hover_push10", "hover", [](Conditions& c) { c.effects.push = Spell{2.0, 2.5, Vec3(6, 8, 0)}; }},
    {"loop_cell_zero", "loop", test::lie(5.0, 0, 0)},
    {"loop_cell_plus3", "loop", test::lie(5.0, 1, 3)},
  };
  return all;
}

struct Result
{
  test::Score score;
  bool        lost{false};         ///< it did not end where it should, crashed, or came apart
  double      jerkiness{0};        ///< N/ms, the RMS change of a rotor's command from one step to the next
  double      power{0};            ///< mean of the sum of thrust^1.5 over all rotors, relative to hover of the same aircraft and load
  double      known{0};            ///< m, RMS error of the estimate of the load's place: no law can do much better than this
  std::vector<double> micros;      ///< us, of each step
};

inline Plan planOf(const Vehicle& vehicle, const std::string& flight)
{
  return flight == "hover" ? Plan::hover(vehicle, {0, 0, 5}) : Plan::load(flight == "back" ? BACK_PLAN : LOOP_PLAN);
}

/// The effects of every flight on the bench, before what the scenario adds.
inline Effects everyEffect(unsigned seed)
{
  return {.rotor_lag = true, .drag = true, .noise = true, .mismatch = true, .wind = true, .seed = seed};
}

using Watch = std::function<void(double since_start, const Plant&, const Thrusts&, const Sight&)>;

inline Result fly(Law& law, const Vehicle& vehicle, const Plan& plan, const Scenario& scenario, unsigned seed, const Watch& watch = {})
{
  constexpr double kDt = Plant::kStep, kHold = 3.0;
  const double     after = scenario.flight == "hover" ? 10.0 : 3.0;
  test::Conditions conditions{.effects = everyEffect(seed), .sensed = true, .hold = kHold};
  scenario.happens(conditions);
  Plant plant(vehicle, MODEL_FILE, conditions.effects);
  plant.reset(plan.state(0));
  test::Onboard onboard(plant, vehicle, conditions.effects);
  if (conditions.silent) {
    onboard.silent = conditions.silent;
  }
  onboard.late = conditions.late;
  Result            result;
  Sight             sight{};
  std::deque<Sight> wire;
  const auto        look = [&](double now) {
    onboard.step(now);
    sight.time = now;
    for (int i = 0; i < 4; ++i) {
      if (const auto state = onboard.uavs[i].state()) {
        sight.own[i] = {*state, onboard.tensions[i], onboard.felt[i]};
      }
    }
    if (const auto formation = onboard.load.formation()) {
      sight.formation = *formation, sight.formation_time = onboard.load.time(), sight.outside = onboard.load.outside();
    }
    wire.push_back(sight);
    while (wire.size() > 1 && wire[1].time <= now - scenario.wire + 1e-9) {
      wire.pop_front();
    }
    Sight given = sight;
    given.heard = wire.front().own;
    given.formation = wire.front().formation, given.formation_time = wire.front().formation_time, given.outside = wire.front().outside;
    return given;
  };

  law.begin(vehicle, plan, 0.0);
  for (long k = std::lround(kHold / kDt); k > 0; --k) {
    const Sight given = look(-static_cast<double>(k) * kDt);
    if (k <= 300) {
      law.step(given);
    }
  }
  const long           steps = std::lround((plan.duration() + after) / kDt);
  std::array<Rotors, 4> last{};
  double               changes = 0, powers = 0, unknown = 0;
  result.micros.reserve(steps);
  for (long k = 0; k < steps; ++k) {
    const double now = static_cast<double>(k) * kDt;
    const Sight  given = look(now);
    const auto   begin = std::chrono::steady_clock::now();
    Thrusts      thrusts = law.step(given);
    result.micros.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - begin).count());
    std::array<UavState, 4> uavs;
    for (int i = 0; i < 4; ++i) {
      uavs[i] = plant.uav(i);
      for (int r = 0; r < 4; ++r) {
        if (!std::isfinite(thrusts[i][r])) {
          result.lost = true;
          thrusts[i][r] = 0;
        }
        thrusts[i][r] = std::clamp(thrusts[i][r], 0.0, vehicle.rotor_max);
        changes += k > 0 ? std::pow(thrusts[i][r] - last[i][r], 2) : 0;
        powers += std::pow(thrusts[i][r], 1.5);
      }
    }
    last = thrusts;
    const State x = plant.formation();
    unknown += (part(given.formation, at::position) - part(x, at::position)).squaredNorm();
    result.score.add(vehicle, x, uavs, thrusts, part(plan.state(now), at::position), kDt);
    if (watch) {
      watch(now, plant, thrusts, given);
    }
    plant.step(thrusts);
    if (!x.allFinite() || result.score.error_end > 8.0) {
      result.lost = true;
      break;
    }
  }
  const double hover = 16 * std::pow((4 * vehicle.uav_mass + vehicle.load_mass) * vehicle.gravity / 16, 1.5);
  result.jerkiness = std::sqrt(changes / (16.0 * static_cast<double>(steps)));
  result.power = powers / static_cast<double>(steps) / hover;
  result.known = std::sqrt(unknown / static_cast<double>(steps));
  result.score.doubted = onboard.doubted;
  const bool around = scenario.flight == "hover" || std::abs(std::abs(result.score.turn_deg) - (scenario.flight == "loop" ? 360 : 0)) < 60;
  result.lost = result.lost || result.score.error_end > 0.5 || result.score.separation_min < 0.55 || !around;
  return result;
}

}  // namespace slung_load::lab
