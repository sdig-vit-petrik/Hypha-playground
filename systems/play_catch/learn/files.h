#pragma once

/// @file
/// Files: all that a game needs of the configuration of play_catch.

#include "teacher.h"

#include "play_catch/aircraft_controller.h"
#include "play_catch/catch_planner.h"

namespace play_catch {

struct Files
{
  Setup           setup;
  Gains           gains;
  Tuning          tuning;
  FlowTuning      flow;
  Teacher::Values teacher;

  /// @p source is systems/play_catch.
  explicit Files(const std::string& source)
    : setup(Setup::load(source + "/config/world.toml")), gains(Gains::load(source + "/config/flight.toml")),
      tuning(Tuning::load(source + "/config/flight.toml")), flow(FlowTuning::load(source + "/config/flow.toml")),
      teacher(Teacher::load(source + "/learn/teacher.toml"))
  {}
};

}  // namespace play_catch
