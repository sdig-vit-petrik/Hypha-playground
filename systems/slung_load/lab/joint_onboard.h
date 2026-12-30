#pragma once

/// @file
/// test::Onboard with a JointPair beside the LoadFilter, on the very same samples.

#include "../test/flight.h"

#include "slung_load/joint_filter.h"

#include <ctime>

namespace slung_load::lab {

struct JointOnboard : test::Onboard
{
  JointPair                  joint;
  double                     micros{0};  ///< of the processor, that the filters took in the last step
  std::optional<JointFilter> single;  ///< if it is there it is fed, and not the pair

  JointOnboard(const Plant& plant, const Vehicle& vehicle, const Effects& effects, const std::optional<JointTuning>& alone = {}, const JointTuning& tuning = {})
    : test::Onboard(plant, vehicle, effects), joint(vehicle, tuning)
  {
    if (alone) {
      single.emplace(vehicle, *alone);
    }
  }

  /// What Onboard::step does, sample by sample in the same order, and each sample also to the joint filters: the cells as they are, doubted or not.
  /// It is not told of `late`: it would need all of an aircraft's samples at one time.
  const Tick* step(double now)
  {
    using test::Part;
    if (k % 2 != 0) {
      ++k;
      micros = 0;
      return nullptr;
    }
    tick_ = Tick{};
    tick_.time = now;
    const bool slow = k % 20 == 0;
    for (int i = 0; i < 4; ++i) {
      auto&     to = tick_.aircraft[i];
      const Imu imu = sensors.uavImu(i);
      felt[i] = {imu.accelerometer, sensors.rotorSpeeds(i)};
      uavs[i].imu(now, imu);
      const bool there = !silent(now, Part::odometry, i);
      if (there) {
        to.imu = imu, to.rotor_speeds = felt[i].rotor_speeds;
      }
      if (slow) {
        const Fix fix = sensors.fix(i);
        if (!silent(now, Part::fix, i)) {
          uavs[i].fix(now, fix);
          if (there) {
            to.fix = fix;
          }
        }
      }
      const auto state = uavs[i].state();
      if (state && there) {
        underway.push_back({now, i, state, {}});
      }
      const double cell = sensors.tension(i);
      const bool   believed = watches[i].believes(now, cell, felt[i], state ? state->velocity.norm() : 0.0);
      const bool   quiet = silent(now, Part::cell, i);
      doubted += believed ? 0.0 : 0.002;
      tensions[i] = quiet || !believed ? std::nullopt : std::optional(cell);
      if (!quiet) {
        to.cell = cell;
      }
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
      tick_.load = imu;
    }
    for (int i = 0; slow && i < 4; ++i) {
      if (const double range = sensors.range(i); !silent(now, Part::range, i)) {
        load.range(i, now, range);
        tick_.aircraft[i].range = range;
      }
    }
    ++k;
    const auto cpu = [] {
      timespec t{};
      clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
      return 1e6 * static_cast<double>(t.tv_sec) + 1e-3 * static_cast<double>(t.tv_nsec);
    };
    const double before = cpu();
    if (single) {
      single->step(tick_);
    } else {
      joint.step(tick_);
    }
    micros = cpu() - before;
    return &tick_;
  }

private:
  Tick tick_{};
};

}  // namespace slung_load::lab
