#pragma once

/// @file
/// A flight of everything in one process: the plant at 1 kHz, four controllers at 500 Hz and the MPC at 20 Hz, whose
/// trajectories arrive some time after their measurement. What it is judged by is the plant's truth.

#include "slung_load/cell_watch.h"
#include "slung_load/formation_pilot.h"
#include "slung_load/load_filter.h"
#include "slung_load/plant.h"
#include "slung_load/sensors.h"
#include "slung_load/uav_filter.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <deque>
#include <numbers>
#include <optional>
#include <set>
#include <vector>

namespace slung_load::test {

inline constexpr UavGains kGains{8.0, 5.0, 220.0, 26.0, 4.0, 4.0};

/// What is seen of a flight, from the truth.
class Score
{
public:
  double error_rms{0}, error_max{0}, error_end{0};  ///< m, of the load from its plan
  double tension_min{1e9}, tension_max{0};
  double separation_min{1e9};
  double turn_deg{0};       ///< of the load around the aircraft, in the vertical plane
  double saturated_max{0};  ///< s, the longest that a rotor was at its most or at nothing
  double heading_end_deg{0};
  double slack_max{0};      ///< s, the longest that a cable was slack
  int    slack_phases{0};   ///< of the cable that had the most: how often it went slack
  double tilt_max_deg{0};   ///< of an aircraft from upright
  double doubted{0};        ///< s, that a load cell was not believed

  void add(const Vehicle& vehicle, const State& x, const std::array<UavState, 4>& uavs, const std::array<Rotors, 4>& thrusts,
           const Vec3& wanted, double dt)
  {
    const double error = (part(x, at::position) - wanted).norm();
    squares_ += error * error;
    error_rms = std::sqrt(squares_ / ++count_);
    error_max = std::max(error_max, error);
    error_end = error;
    Vec3 middle = Vec3::Zero();
    heading_end_deg = 0;
    for (int i = 0; i < 4; ++i) {
      tension_min = std::min(tension_min, x[at::tension(i)]);
      tension_max = std::max(tension_max, x[at::tension(i)]);
      tilt_max_deg = std::max(tilt_max_deg, std::acos(std::clamp((uavs[i].attitude * Vec3::UnitZ()).z(), -1.0, 1.0)) * 180 / std::numbers::pi);
      if (x[at::tension(i)] > 0) {
        slack_[i] = 0;
      } else {
        slack_phases = std::max(slack_phases, phases_[i] += slack_[i] == 0);
        slack_max = std::max(slack_max, slack_[i] += dt);
      }
      middle += uavs[i].position / 4;
      const Vec3 nose = uavs[i].attitude * Vec3::UnitX();
      heading_end_deg = std::max(heading_end_deg, std::abs(std::atan2(nose.y(), nose.x())) * 180 / std::numbers::pi);
      for (int j = i + 1; j < 4; ++j) {
        separation_min = std::min(separation_min, (uavs[i].position - uavs[j].position).norm());
      }
      for (int r = 0; r < 4; ++r) {
        const bool edge = thrusts[i][r] <= 1e-6 || thrusts[i][r] >= vehicle.rotor_max - 1e-6;
        saturated_[i][r] = edge ? saturated_[i][r] + dt : 0.0;
        saturated_max = std::max(saturated_max, saturated_[i][r]);
      }
    }
    const Vec3   down = part(x, at::position) - middle;
    const double angle = std::atan2(down.x(), -down.z()) * 180 / std::numbers::pi;
    if (count_ > 1) {
      turn_deg += std::remainder(angle - angle_, 360.0);
    }
    angle_ = angle;
  }

private:
  double                                squares_{0}, angle_{0};
  long                                  count_{0};
  std::array<std::array<double, 4>, 4> saturated_{};
  std::array<double, 4>                slack_{};
  std::array<int, 4>                   phases_{};
};

/// What can fall silent on board; those of which there is one have the index 0.
enum class Part { fix, odometry, cell, load_imu, range, mpc };

/// The sensors, the filters of the aircraft and that of the load, fed as in a flight: step() every 1 ms.
struct Onboard
{
  Sensors                sensors;
  std::vector<UavFilter> uavs;
  std::vector<CellWatch> watches;
  LoadFilter             load;
  std::array<std::optional<double>, 4> tensions{};
  std::array<Felt, 4>    felt{};
  long                   k{0};
  double                 doubted{0.0};  ///< s, that a load cell was not believed
  double                 late{0.0};     ///< s that what the aircraft say needs to the load
  struct Said
  {
    double                  time;
    int                     i;
    std::optional<UavState> state;
    std::optional<double>   tension;
  };
  std::deque<Said> underway{};
  std::function<bool(double, Part, int)> silent{[](double, Part, int) { return false; }};

  Vehicle              vehicle;
  Effects              effects;
  const Plant*         plant;
  std::array<Vec3, 4>  pulls{Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};
  double               pull_off{0}, pull_squares{0};
  long                 pull_count{0};

  Onboard(const Plant& plant, const Vehicle& vehicle, const Effects& effects)
    : sensors(plant, vehicle, effects), vehicle(vehicle), effects(effects), plant(&plant), uavs(4, UavFilter(vehicle)), watches(4, CellWatch(vehicle)), load(vehicle)
  {}

  void step(double now)
  {
    if (k % 2 == 0) {
      for (int i = 0; i < 4; ++i) {
        const Imu imu = sensors.uavImu(i);
        felt[i] = {imu.accelerometer, sensors.rotorSpeeds(i)};
        uavs[i].imu(now, imu);
        if (const Fix fix = k % 20 == 0 ? sensors.fix(i) : Fix{}; k % 20 == 0 && !silent(now, Part::fix, i)) {
          uavs[i].fix(now, fix);
        }
        const auto state = uavs[i].state();
        if (state && !silent(now, Part::odometry, i)) {
          underway.push_back({now, i, state, {}});
        }
        double cell = sensors.tension(i);
        if (effects.no_cell) {
          double     thrust = 0;
          const Vec3 velocity = state ? state->velocity : Vec3::Zero(), up = state ? state->attitude * Vec3::UnitZ() : Vec3::UnitZ();
          for (double speed : felt[i].rotor_speeds) {
            thrust += sensors.strength(i) * vehicle.thrustOf(speed) * (effects.inflow > 0 ? vehicle.keeps(speed, velocity.dot(up)) : 1.0);
          }
          const Vec3 all = vehicle.uav_mass * felt[i].accelerometer - Vec3(0, 0, thrust);
          pulls[i] += 0.002 / 0.02 * (all - pulls[i]);
          cell = pulls[i].norm();
          if (state) {
            const double was = plant->tension(i);
            pull_off = std::max(pull_off, std::abs(cell - was));
            pull_squares += (cell - was) * (cell - was);
            ++pull_count;
          }
        }
        const bool   believed = effects.no_cell || watches[i].believes(now, cell, felt[i], state ? state->velocity.norm() : 0.0);
        doubted += believed ? 0.0 : 0.002;
        tensions[i] = silent(now, Part::cell, i) || !believed ? std::nullopt : std::optional(cell);
        if (tensions[i]) {
          underway.push_back({now, i, {}, cell});
        }
      }
      for (; !underway.empty() && underway.front().time <= now - late + 1e-9; underway.pop_front()) {
        const Said& said = underway.front();
        if (said.state) {
          load.uav(said.i, said.time, *said.state);
        } else {
          load.tension(said.i, said.time, *said.tension);
        }
      }
      if (const Imu imu = sensors.loadImu(); !silent(now, Part::load_imu, 0)) {
        load.imu(now, imu);
      }
      for (int i = 0; k % 20 == 0 && i < 4; ++i) {
        if (const double range = sensors.range(i); !silent(now, Part::range, i)) {
          load.range(i, now, range);
        }
      }
    }
    ++k;
  }
};

struct Conditions
{
  double        start{0.0};         ///< the time at which the plan starts
  double        after{3.0};         ///< s of hover past its end
  Vec3          beside{Vec3::Zero()};  ///< of the whole formation, at the start
  double        arrival{0.02};      ///< s from a measurement to its trajectories
  int           replaced{-1};       ///< the step of the MPC at which a new one, that knows nothing, takes over
  Effects       effects{};
  bool          told{false};        ///< the MPC knows the mass of the load and the wind
  bool          sensed{false};      ///< it flies on what the filters make of the sensors, not on the truth
  double        hold{0.0};          ///< s before the start in which everything stands still, and is measured
  /// Called every step, before the controllers: for what is only to look at the flight.
  std::function<void(double, const Plant&)> watch{};
  std::set<int> missed{};           ///< steps of the MPC that do not happen
  std::function<bool(double, Part, int)> silent{};  ///< what says nothing, and when; all but the MPC only with `sensed`
  double                late{0.0};  ///< s, of what the aircraft say to the load's estimator
  double                lead{0.0};  ///< s, the lag that the rotors are to seem to have
  double                lag_known{1.0};  ///< times the true lag
  UavGains              gains{kGains};
  double                lost{0.0};  ///< of the trajectories, each aircraft's by itself, this share does not arrive
};

/// Something that goes wrong, by its name; for good, if no other time is in the name.
struct Fault
{
  const char*                     name;
  bool                            loop;  ///< in the loop, 5 s after its start; else in a hover and on the way back, after 2 s
  std::function<void(Conditions&)> happens;
  double                           far{0.5};      ///< m, that the load may go from its plan
  bool                             slack{false};  ///< a cable may go slack
};

inline std::function<void(Conditions&)> silence(Part part, double from, double until = 1e9)
{
  return [=](Conditions& c) {
    c.silent = [=](double now, Part what, int i) { return what == part && i == 0 && now >= from && now < until; };
  };
}

inline std::function<void(Conditions&)> lie(double from, double factor, double offset)
{
  return [=](Conditions& c) { c.effects.cell = Lie{from, 1e9, factor, offset}; };
}

inline const std::vector<Fault>& faults()
{
  static const std::vector<Fault> all{
    {"push", false, [](Conditions& c) { c.effects.push = Spell{2.0, 2.5, Vec3(6, 8, 0)}; }, 0.9},  // 5 N s on 2 kg
    {"gust", false, [](Conditions& c) { c.effects.gust = Spell{2.0, 4.0, Vec3(-3, 4, 0)}; }},
    {"mpc", false, silence(Part::mpc, 2.0)},
    {"lost", true, [](Conditions& c) { c.lost = 0.2; }},
    {"late", true, [](Conditions& c) { c.late = 0.02; }},
    {"mpc_200ms", true, silence(Part::mpc, 5.0, 5.2)},
    {"mpc_loop", true, silence(Part::mpc, 5.0)},
    {"mpc_top", true, silence(Part::mpc, 5.9)},
    {"mpc_back", true, silence(Part::mpc, 4.5, 6.5)},
    {"mpc_back_soon", true, silence(Part::mpc, 4.5, 5.5)},
    {"cell_back_soon", true, silence(Part::cell, 4.2, 5.8)},
    {"odometry_back_soon", true, silence(Part::odometry, 4.0, 5.3)},
    {"mpc_restarts", true, [](Conditions& c) {
       silence(Part::mpc, 5.5, 6.5)(c);
       c.replaced = 130;
     }},
    {"cell", true, silence(Part::cell, 5.0)},
    {"odometry", true, silence(Part::odometry, 5.0)},
    {"load_imu", true, silence(Part::load_imu, 5.0)},
    // one cable slack for half a second; all four, for one; and some in the loop
    {"knock", false, [](Conditions& c) { c.effects.knock = Spell{2.0, 2.3, Vec3(-24, -24, -21)}; }, 0.5, true},
    {"lift", false, [](Conditions& c) { c.effects.push = Spell{2.0, 2.4, Vec3(0, 0, 35)}; }, 1.6, true},
    {"storm", true, [](Conditions& c) { c.effects.wind_mean = 8.0; }, 1.2, true},
    {"other_load", true, [](Conditions& c) { c.effects.mass_off = 0.4; }, 0.8, true},
    {"other_rotors", true, [](Conditions& c) { c.effects.thrust_off = 0.15; }},
    // the load cell of the first aircraft lies
    {"cell_hover", false, lie(2.0, 0, 0)},
    {"cell_zero", true, lie(5.0, 0, 0)},
    {"cell_stuck", true, lie(5.0, 0, 10), 0.8, true},
    {"cell_half", true, lie(5.0, 0.5, 0), 0.8, true},
    {"cell_twice", true, lie(5.0, 2, 0)},
    {"cell_plus", true, lie(5.0, 1, 8)},
  };
  return all;
}

inline Score fly(const Vehicle& vehicle, const Plan& plan, const Conditions& conditions = {})
{
  Plant plant(vehicle, MODEL_FILE, conditions.effects);
  State start = plan.state(0);
  start.head<3>() += conditions.beside;
  plant.reset(start);
  std::optional<FormationPilot>               pilot(std::in_place, vehicle);
  std::vector<UavController>                  controllers(4, UavController(vehicle, conditions.gains));
  std::optional<FormationPilot::Trajectories> sent;
  double                                      arrives = 0;
  std::array<Rotors, 4>                       thrusts{};
  Score                                       score;
  std::ofstream                               log;
  if (const char* file = std::getenv("FLIGHT_LOG")) {
    log.open(file);
  }

  for (int i = 0; i < 4; ++i) {
    controllers[i].own(ownPath(vehicle, plan, conditions.start, i));
  }
  Random     radio(conditions.effects.seed + 2'000'000);
  Onboard    onboard(plant, vehicle, conditions.effects);
  if (conditions.silent) {
    onboard.silent = conditions.silent;
  }
  onboard.late = conditions.late;
  // as the node of the MPC: the last formation that was given out, until it is 0.1 s old
  struct
  {
    double  time{-1e9};
    State   formation;
    Outside outside{};
  } given;
  const auto plans = [&](double now) -> std::optional<FormationPilot::Trajectories> {
    if (!conditions.sensed) {
      given = {now, plant.formation(), conditions.told ? Outside{plant.loadMass(), plant.wind()} : vehicle.still()};
    }
    if (now - given.time > 0.1) {
      return std::nullopt;
    }
    return pilot->step(now, given.time, given.formation, plan, conditions.start, given.outside);
  };
  const auto aircraft = [&](int i) { return conditions.sensed ? onboard.uavs[i].state().value() : plant.uav(i); };
  const auto tension = [&](int i) { return conditions.sensed ? onboard.tensions[i] : std::optional(plant.tension(i)); };
  const auto felt = [&](int i) { return conditions.sensed ? std::optional<Felt>(onboard.felt[i]) : std::nullopt; };
  const auto look = [&](double now) {
    if (conditions.sensed) {
      onboard.step(now);
      if (const auto formation = onboard.load.formation(); formation && onboard.load.time() > given.time) {
        given = {onboard.load.time(), *formation, onboard.load.outside()};
      }
    }
    if (conditions.watch) {
      conditions.watch(now, plant);
    }
  };
  for (long k = std::lround(conditions.hold / Plant::kStep); k > 0; --k) {
    look(conditions.start - static_cast<double>(k) * Plant::kStep);
  }
  // before the start the formation is held, and the first trajectories are made
  for (int k = 0; k < 2; ++k) {
    const double now = conditions.start - (2 - k) * 0.05;
    const auto   ways = plans(now);
    for (int i = 0; ways && i < 4; ++i) {
      controllers[i].follow((*ways)[i]);
      controllers[i].step(now + 0.05, aircraft(i), tension(i));
    }
  }
  const long steps = std::lround((plan.duration() + conditions.after) / Plant::kStep);
  for (long k = 0; k < steps; ++k) {
    const double now = conditions.start + static_cast<double>(k) * Plant::kStep;
    look(now);
    if (k == 50 * conditions.replaced) {
      pilot.emplace(vehicle);
    }
    if (k % 50 == 0 && !conditions.missed.contains(static_cast<int>(k / 50)) &&
        !(conditions.silent && conditions.silent(now, Part::mpc, 0))) {
      sent = plans(now);  // without them the aircraft fly on along what they have
      arrives = now + conditions.arrival;
    }
    if (sent && now >= arrives - 1e-9) {
      for (int i = 0; i < 4; ++i) {
        if (conditions.lost == 0.0 || radio.uniform(0.0, 1.0) >= conditions.lost) {
          controllers[i].follow((*sent)[i]);
        }
      }
      sent.reset();
    }
    std::array<UavState, 4> uavs;
    for (int i = 0; i < 4; ++i) {
      uavs[i] = plant.uav(i);
      if (k % 2 == 0) {
        thrusts[i] = controllers[i].step(now, aircraft(i), tension(i), felt(i)).value();
        if (conditions.lead > 0) {
          for (int r = 0; r < 4; ++r) {
            const double is = plant.rotorSpeeds(i)[r], to = is + (vehicle.speedOf(thrusts[i][r]) - is) * conditions.lag_known * vehicle.rotor_lag / conditions.lead;
            thrusts[i][r] = vehicle.thrustOf(std::clamp(to, 0.0, vehicle.rotor_speed_max));
          }
        }
      }
    }
    const State x = plant.formation();
    const Vec3  wanted = plan.state(now - conditions.start).head<3>();
    score.add(vehicle, x, uavs, thrusts, wanted, Plant::kStep);
    if (log && k % 10 == 0) {
      log << now - conditions.start << ',' << x.head<3>().transpose().format(Eigen::IOFormat(6, 0, ",")) << ','
          << wanted.transpose().format(Eigen::IOFormat(6, 0, ","));
      for (int i = 0; i < 4; ++i) {
        log << ',' << x[at::tension(i)] << ',' << plan.state(now - conditions.start)[at::tension(i)] << ','
            << thrusts[i][0] + thrusts[i][1] + thrusts[i][2] + thrusts[i][3];
      }
      log << ',' << pilot->solution().seconds << '\n';
    }
    plant.step(thrusts);
  }
  score.doubted = onboard.doubted;
  if (conditions.effects.no_cell) {
    std::printf("(pull off by %.1f N RMS, %.1f most) ", std::sqrt(onboard.pull_squares / std::max(1L, onboard.pull_count)), onboard.pull_off);
  }
  std::printf("load %.1f cm RMS, %.1f cm at most, %.1f cm at the end; tension %.2f to %.1f N; apart %.2f m; turn %.0f deg; "
              "a rotor at its limit for %.0f ms; nose %.1f deg off at the end; slack %d times, %.0f ms at most; tilt %.0f deg; a cell doubted for %.1f s\n",
              100 * score.error_rms, 100 * score.error_max, 100 * score.error_end, score.tension_min, score.tension_max,
              score.separation_min, score.turn_deg, 1000 * score.saturated_max, score.heading_end_deg, score.slack_phases,
              1000 * score.slack_max, score.tilt_max_deg, score.doubted);
  return score;
}

}  // namespace slung_load::test
