#pragma once

/// @file
/// The bench: flies a Law through a scenario with a seed and scores it from the truth. Every law sees the same worlds.

#include "../test/flight.h"
#include "joint_onboard.h"
#include "law.h"

#include <chrono>
#include <ctime>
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
  bool                                   other_vehicle{false};  ///< what flies is not the vehicle of the file (strange())
};

/// The vehicle that really flies, when nobody who flies it knows it well.
inline Vehicle strange(Vehicle vehicle, unsigned seed)
{
  Random     random(seed + 7000000);
  const auto off = [&](double part) { return random.uniform(1.0 - part, 1.0 + part); };
  vehicle.uav_mass *= off(0.03);
  vehicle.rotor_lag *= off(0.25);
  vehicle.load_area *= off(0.3), vehicle.uav_area *= off(0.3), vehicle.cable_damping *= off(0.5);
  for (int k = 0; k < 3; ++k) {
    vehicle.uav_inertia[k] *= off(0.15), vehicle.load_inertia[k] *= off(0.2), vehicle.uav_hook[k] += random.uniform(-0.01, 0.01);
    for (Vec3& hook : vehicle.load_hooks) {
      hook[k] += random.uniform(-0.01, 0.01);
    }
  }
  // no body has more about one axis than about the other two together, and both the flat load and the aircraft are near that edge
  for (Vec3* inertia : {&vehicle.load_inertia, &vehicle.uav_inertia}) {
    inertia->z() = std::min(inertia->z(), inertia->x() + inertia->y());
  }
  return vehicle;
}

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
  const auto loss = [](bool cut) {
    return [=](Conditions& c) {
      Random              random(c.effects.seed + 5000000);
      const Effects::Loss what{random.uniform(1.0, 12.0), static_cast<int>(random.uniform(0.0, 3.999))};
      (cut ? c.effects.cut : c.effects.dead) = what;
    };
  };
  const auto real = [](Conditions& c) {
    c.effects.harsh = {.stiffer = 10.0, .substeps = 2, .inflow = 0.39, .rotor_drag = 1.0, .jets = 1.0, .cable_area = 0.01, .spin_down = 0.045,
                       .late = 2, .fix_wander = 0.02, .imu_noise = 3.0, .speed_off = 0.01, .range_off = 0.03};
  };
  // every part of the harsh world between 0.4 and 2.5 times as strong, each by itself
  const auto wild = [=](Conditions& c) {
    real(c);
    Random     random(c.effects.seed + 6000000);
    const auto times = [&] { return std::exp(random.uniform(-std::log(2.5), std::log(2.5))); };
    Harsh&     h = c.effects.harsh;
    h.stiffer *= times(), h.substeps = 4, h.inflow *= times(), h.rotor_drag *= times(), h.jets *= times(), h.cable_area *= times();
    h.spin_down = 0.03 + 0.015 * times(), h.late = static_cast<int>(random.uniform(0.0, 5.999)), h.fix_wander *= times();
    h.imu_noise *= times(), h.speed_off *= times(), h.range_off *= times();
  };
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
    // for good, at a moment of the loop that the seed says, to an aircraft that it says
    {"loop_cut", "loop", loss(true)},
    {"loop_dead", "loop", loss(false)},
    // the same in a harsh world: sizes from blade element theory, data sheets and the literature, none of them measured
    {"real_loop", "loop", real},
    {"real_back", "back", real},
    {"real_hover", "hover", real},
    {"real_loop_wind6", "loop", [=](Conditions& c) { real(c), wind(6)(c); }},
    {"real_loop_mass40", "loop", [=](Conditions& c) { real(c), mass(0.4)(c); }},
    {"real_hover_lift50", "hover", [=](Conditions& c) { real(c), lift(50)(c); }},
    // a world and a vehicle that nobody has tuned for
    {"wild_world", "loop", wild},
    {"other_vehicle", "loop", [](Conditions&) {}, 0.005, true},
    {"other_hover", "hover", [](Conditions&) {}, 0.005, true},
    {"wild_loop", "loop", wild, 0.005, true},
    {"wild_hover", "hover", wild, 0.005, true},
    {"wild_loop_wind6", "loop", [=](Conditions& c) { wild(c), wind(6)(c); }, 0.005, true},
    {"wild_loop_cut", "loop", [=](Conditions& c) { wild(c), loss(true)(c); }, 0.005, true},
    // one of its parts at a time
    {"part_jets", "loop", [](Conditions& c) { c.effects.harsh.jets = 1.0; }},
    {"part_inflow", "loop", [](Conditions& c) { c.effects.harsh.inflow = 0.39; }},
    {"part_rotor_drag", "loop", [](Conditions& c) { c.effects.harsh.rotor_drag = 1.0; }},
    {"part_stiff", "loop", [](Conditions& c) { c.effects.harsh.stiffer = 10.0, c.effects.harsh.substeps = 2; }},
    {"part_late", "loop", [](Conditions& c) { c.effects.harsh.late = 3; }},
    {"part_wander", "loop", [](Conditions& c) { c.effects.harsh.fix_wander = 0.02; }},
    {"part_spin_down", "loop", [](Conditions& c) { c.effects.harsh.spin_down = 0.06; }},
  };
  return all;
}

/// m, between two aircraft: less, and their rotors can touch. A rotor's axis is 0.25 from the middle and its tip 0.115 farther (formation.xml).
inline constexpr double kTouch = 0.73;

struct Result
{
  test::Score score;
  bool        lost{false};         ///< it did not end where it should, crashed, or came apart
  double      jerkiness{0};        ///< N/ms, the RMS change of a rotor's command from one step to the next
  double      power{0};            ///< mean of the sum of thrust^1.5 over all rotors, relative to hover of the same aircraft and load
  double      known{0};            ///< m, RMS error of the load's estimated place, at the time that the estimate says it is of
  std::vector<double> micros;      ///< us, of each step
  std::vector<double> law_cpu, joint_cpu;  ///< us of the processor on the law and, with ESTIMATOR=joint, on its filter: what others do on the machine is not in it
};

/// us that this thread has had the processor.
inline double processorTime()
{
  timespec t{};
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
  return 1e6 * static_cast<double>(t.tv_sec) + 1e-3 * static_cast<double>(t.tv_nsec);
}

inline Plan planOf(const Vehicle& vehicle, const std::string& flight)
{
  const std::string plans = std::getenv("PLANS") != nullptr ? std::getenv("PLANS") : "";
  if (plans == "wide" && flight != "back") {
    return Plan::load(flight == "hover" ? HOVER_WIDE : LOOP_WIDE);  // cables 60 degrees from the vertical, not 29
  }
  if (plans == "free" && flight != "back") {
    return Plan::load(flight == "hover" ? HOVER_FREE : LOOP_FREE);  // no angle is given: the formation is what power against deviation makes of it
  }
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
  Plant plant(scenario.other_vehicle ? strange(vehicle, seed) : vehicle, MODEL_FILE, conditions.effects);
  plant.reset(plan.state(0));
  test::Onboard plain(plant, vehicle, conditions.effects);
  // ESTIMATOR=joint in the environment: the formation comes from lab/joint_filter.h and not from LoadFilter; all else, and every sample, stays the same
  std::optional<JointOnboard> joint;
  if (const char* which = std::getenv("ESTIMATOR"); which != nullptr && std::string(which) == "joint") {
    joint.emplace(plant, vehicle, conditions.effects);
  }
  test::Onboard& onboard = joint ? *joint : plain;
  if (conditions.silent) {
    onboard.silent = conditions.silent;
  }
  onboard.late = conditions.late;
  Result            result;
  Sight             sight{};
  std::deque<Sight> wire;
  const auto        look = [&](double now) {
    joint ? static_cast<void>(joint->step(now)) : onboard.step(now);
    sight.time = now;
    for (int i = 0; i < 4; ++i) {
      if (const auto state = onboard.uavs[i].state()) {
        sight.own[i] = {*state, onboard.tensions[i], onboard.felt[i]};
      }
    }
    if (const auto formation = joint ? joint->joint.formation() : std::nullopt) {
      sight.formation = *formation, sight.formation_time = joint->joint.time(), sight.outside = joint->joint.outside(), sight.learnt = joint->joint.learnt();
    } else if (const auto formation = joint ? std::nullopt : onboard.load.formation()) {
      sight.formation = *formation, sight.formation_time = onboard.load.time(), sight.outside = onboard.load.outside();
    }
    wire.push_back(sight);
    while (wire.size() > 1 && wire[1].time <= now - scenario.wire + 1e-9) {
      wire.pop_front();
    }
    Sight given = sight;
    given.heard = wire.front().own;
    given.formation = wire.front().formation, given.formation_time = wire.front().formation_time, given.outside = wire.front().outside, given.learnt = wire.front().learnt;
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
  std::deque<std::pair<double, Vec3>> truth;  ///< of the last 0.2 s
  result.micros.reserve(steps);
  for (long k = 0; k < steps; ++k) {
    const double now = static_cast<double>(k) * kDt;
    const Sight  given = look(now);
    const double cpu = processorTime();
    const auto   begin = std::chrono::steady_clock::now();
    Thrusts      thrusts = law.step(given);
    result.micros.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - begin).count());
    result.law_cpu.push_back(processorTime() - cpu);
    result.joint_cpu.push_back(joint ? joint->micros : 0.0);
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
    truth.emplace_back(now, part(x, at::position));
    if (truth.size() > 200) {
      truth.pop_front();
    }
    const auto then = std::ranges::find_if(truth, [&](const auto& t) { return t.first >= given.formation_time - 1e-6; });
    unknown += (part(given.formation, at::position) - (then == truth.end() ? truth.front() : *then).second).squaredNorm();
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
  const bool broken = conditions.effects.cut || conditions.effects.dead;
  // with a cable cut or an aircraft hanging on the load, that rests lower: statics (notes/plan.md) say by 0.8 to 1.4 m if nobody is told
  const bool astray = broken ? result.score.error_end > 2.5 || part(plant.formation(), at::position).z() < 1.0 : result.score.error_end > 0.5 || !around;
  result.lost = result.lost || astray || result.score.separation_min < kTouch;
  return result;
}

}  // namespace slung_load::lab
