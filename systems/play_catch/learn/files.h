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

  /// @p source is systems/play_catch. The stroke is flown in world_peg.toml.
  explicit Files(const std::string& source, const std::string& world = "world.toml")
    : setup(Setup::load(source + "/config/" + world)), gains(Gains::load(source + "/config/flight.toml")),
      tuning(Tuning::load(source + "/config/flight.toml")), flow(FlowTuning::load(source + "/config/flow.toml")),
      teacher(Teacher::load(source + "/learn/teacher.toml"))
  {}
};

}  // namespace play_catch
