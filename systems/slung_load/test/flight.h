#pragma once

/// @file
/// A flight of everything in one process: the plant at 1 kHz, four controllers at 500 Hz and the MPC at 20 Hz, whose
/// trajectories arrive some time after their measurement. What it is judged by is the plant's truth.

#include "slung_load/formation_pilot.h"
#include "slung_load/plant.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <functional>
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
  /// Called every step, before the controllers: for what is only to look at the flight.
  std::function<void(double, const Plant&)> watch{};
  std::set<int> missed{};           ///< steps of the MPC that do not happen
};

inline Score fly(const Vehicle& vehicle, const Plan& plan, const Conditions& conditions = {})
{
  Plant plant(vehicle, MODEL_FILE, conditions.effects);
  State start = plan.state(0);
  start.head<3>() += conditions.beside;
  plant.reset(start);
  std::optional<FormationPilot>               pilot(std::in_place, vehicle);
  std::vector<UavController>                  controllers(4, UavController(vehicle, kGains));
  std::optional<FormationPilot::Trajectories> sent;
  double                                      arrives = 0;
  std::array<Rotors, 4>                       thrusts{};
  Score                                       score;
  std::ofstream                               log;
  if (const char* file = std::getenv("FLIGHT_LOG")) {
    log.open(file);
  }

  const auto know = [&] { return conditions.told ? Outside{plant.loadMass(), plant.wind()} : vehicle.still(); };
  // before the start the formation is held, and the first trajectories are made
  for (int k = 0; k < 2; ++k) {
    const double now = conditions.start - (2 - k) * 0.05;
    const auto   ways = pilot->step(now, now, plant.formation(), plan, conditions.start, know());
    for (int i = 0; ways && i < 4; ++i) {
      controllers[i].follow((*ways)[i]);
      controllers[i].step(now + 0.05, plant.uav(i), plant.tension(i));
    }
  }
  const long steps = std::lround((plan.duration() + conditions.after) / Plant::kStep);
  for (long k = 0; k < steps; ++k) {
    const double now = conditions.start + static_cast<double>(k) * Plant::kStep;
    if (k == 50 * conditions.replaced) {
      pilot.emplace(vehicle);
    }
    if (k % 50 == 0 && !conditions.missed.contains(static_cast<int>(k / 50))) {
      sent = pilot->step(now, now, plant.formation(), plan, conditions.start, know());
      arrives = now + conditions.arrival;
    }
    if (sent && now >= arrives - 1e-9) {
      for (int i = 0; i < 4; ++i) {
        controllers[i].follow((*sent)[i]);
      }
      sent.reset();
    }
    if (conditions.watch) {
      conditions.watch(now, plant);
    }
    std::array<UavState, 4> uavs;
    for (int i = 0; i < 4; ++i) {
      uavs[i] = plant.uav(i);
      if (k % 2 == 0) {
        thrusts[i] = controllers[i].step(now, uavs[i], plant.tension(i)).value();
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
  std::printf("load %.1f cm RMS, %.1f cm at most, %.1f cm at the end; tension %.2f to %.1f N; apart %.2f m; turn %.0f deg; "
              "a rotor at its limit for %.0f ms; nose %.1f deg off at the end\n",
              100 * score.error_rms, 100 * score.error_max, 100 * score.error_end, score.tension_min, score.tension_max,
              score.separation_min, score.turn_deg, 1000 * score.saturated_max, score.heading_end_deg);
  return score;
}

}  // namespace slung_load::test
