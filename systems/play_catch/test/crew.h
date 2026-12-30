#pragma once

/// @file
/// Crew: the world, and in each aircraft its filter and its controller, in one process and without the bus.

#include "play_catch/aircraft_controller.h"
#include "play_catch/plant.h"
#include "play_catch/sensors.h"

#include "slung_load/uav_filter.h"

#include <algorithm>
#include <array>
#include <deque>

namespace play_catch {

class Crew
{
public:
  /// The aircraft take the world for the one of @p setup. It is @p world.
  Crew(const Setup& setup, const Gains& gains, const Effects& effects, const Setup& world) : plant(world, effects), sensors(plant, world, effects)
  {
    for (int i = 0; i < kAircraft; ++i) {
      filters.emplace_back(setup.aircraft);
      controllers.emplace_back(setup, gains, i);
    }
    thrusts.fill({});
    for (Rotors& each : thrusts) {
      each.fill(setup.aircraft.uav_mass * setup.aircraft.gravity / 4);
    }
  }

  Crew(const Setup& setup, const Gains& gains, const Effects& effects) : Crew(setup, gains, effects, setup) {}

  /// All fly that course, as far as it goes and a second more.
  void fly(const Setup& setup, const Course& course)
  {
    for (int i = 0; i < kAircraft; ++i) {
      controllers[i].follow(pathOf(setup, course, i, plant.time(), std::max(0.0, course.end() - plant.time()) + 1.0, heights.tooHigh()[i]));
    }
  }

  /// The aircraft look at each other. From then on states are put right by it, and so is what they fly.
  void look()
  {
    if (const auto sights = sensors.sights()) {
      heights.see(plant.time(), said, *sights);
    }
  }

  /// One step of the world and, when it is their turn, of the aircraft.
  void step()
  {
    plant.step(thrusts);
    ++steps_;
    for (int i = 0; i < kAircraft && steps_ % every == 0; ++i) {
      const slung_load::Imu imu = sensors.imu(i);
      if (steps_ % 20 == 0) {
        filters[i].fix(plant.time(), sensors.fix(i));
      }
      filters[i].imu(plant.time(), imu);
      if (const auto state = filters[i].state()) {
        said[i] = states[i] = *state;
        states[i].position.z() -= heights.tooHigh()[i];
        if (const auto rotors = controllers[i].step(plant.time(), *state, Felt{imu.accelerometer, sensors.rotorSpeeds(i)})) {
          thrusts[i] = *rotors;
        }
      }
    }
  }

  int                                 every{1};  ///< steps of the world between two of the aircraft
  Plant                               plant;
  Sensors                             sensors;
  std::deque<slung_load::UavFilter>   filters;
  std::deque<AircraftController>      controllers;
  Heights                             heights;
  std::array<UavState, kAircraft>     said{}, states{};  ///< by its own fix, and against the others
  std::array<Rotors, kAircraft>       thrusts;

private:
  long steps_{0};
};

}  // namespace play_catch
