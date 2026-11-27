// The reference comparison: upstream's LineTracker, compiled unchanged against the ROS shim of the
// Hypha example examples/mrs (test/reference, a separate executable: it shares no symbol with the port),
// and this port's LineTracker are given the same UAV states, the same events at the same steps and the
// same clock. Their TrackerCommand is compared field by field at every step.
//
// The UAV states come from the port's tracker flying a closed loop (the UAV follows the command), so the
// scenario is a realistic flight; the reference replays them open loop. If the two trackers disagree the
// states stop describing one flight, which the comparison shows at the first step they differ.

#include "tracker_rig.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace {

using mrs_uav_trackers::line_tracker::LineTracker;

struct Event
{
  std::string         name;
  std::vector<double> numbers;
};

/// The steps of the scenario (10 ms apart, the first at 20 s) and what happens before each.
std::map<int, Event> events() {
  return {
      {50, {"activate", {}}},
      {70, {"goto", {12.0, 4.0, 3.0, 1.0}}},
      {500, {"goto", {-5.0, 8.0, 1.0, -2.5}}},       // a new goto in flight
      {1000, {"hover", {}}},                         // a hover in flight
      {1200, {"constraints", {1.5, 0.5, 0.4, 0.2, 0.25}}},
      {1210, {"goto", {3.0, 3.0, 2.0, 0.0}}},
      {1500, {"activate_last", {}}},                 // the tracker takes its own last command again, in flight
      {1700, {"goto", {-20.0, 0.0, 6.0, 3.0}}},
      {1900, {"reset_static", {}}},
      {2000, {"goto", {5.0, 5.0, 2.0, 2.0}}},
      {2300, {"deactivate", {}}},
      {2310, {"activate", {}}},                      // from the state of the UAV, which was following nothing
      {2320, {"goto", {0.0, 0.0, 2.0, 0.0}}},
      {3200, {"none", {}}},
  };
}

struct Row
{
  bool   has_cmd = false;
  double values[11] = {};  // stamp seconds, x y z heading, vx vy vz, heading_rate, az (see below)
  std::string flags;
};

const char *kFields[] = {"stamp_ns", "x", "y", "z", "heading", "vx", "vy", "vz", "heading_rate", "ax", "ay", "az"};

struct Output
{
  bool                has_cmd = false;
  std::vector<double> fields;  // kFields
  std::string         flags;
};

std::vector<Output> readOutput(const std::string &path) {

  std::ifstream       file(path);
  std::vector<Output> rows;
  std::string         line;

  while (std::getline(file, line)) {

    std::stringstream fields(line);
    std::string       field;
    Output            row;

    std::getline(fields, field, ',');  // the step
    std::getline(fields, field, ',');
    row.has_cmd = field == "1";

    if (row.has_cmd) {
      for (size_t i = 0; i < std::size(kFields); i++) {
        std::getline(fields, field, ',');
        row.fields.push_back(std::stod(field));
      }
      std::getline(fields, row.flags, ',');
    }

    rows.push_back(row);
  }

  return rows;
}

Output outputOf(const std::optional<mrs_msgs::TrackerCommand> &cmd) {

  Output row;
  row.has_cmd = cmd.has_value();

  if (cmd) {
    row.fields = {double(std::int64_t(cmd->header.stamp.secs) * 1'000'000'000 + cmd->header.stamp.nsecs),
                  cmd->position.x,
                  cmd->position.y,
                  cmd->position.z,
                  cmd->heading,
                  cmd->velocity.x,
                  cmd->velocity.y,
                  cmd->velocity.z,
                  cmd->heading_rate,
                  cmd->acceleration.x,
                  cmd->acceleration.y,
                  cmd->acceleration.z};
    std::ostringstream flags;
    flags << int(cmd->use_position_horizontal) << int(cmd->use_position_vertical) << int(cmd->use_heading) << int(cmd->use_heading_rate)
          << int(cmd->use_velocity_vertical) << int(cmd->use_velocity_horizontal) << int(cmd->use_acceleration);
    row.flags = flags.str();
  }

  return row;
}

TEST(ReferenceComparison, TheTrackerOfThePortAndUpstreamsTrackerGiveTheSameCommandAtEveryStep) {

  const std::string scenario_file = std::string(::testing::TempDir()) + "line_tracker_scenario.csv";
  const std::string output_file   = std::string(::testing::TempDir()) + "line_tracker_reference.csv";

  // | ---------------- the port's tracker flies the scenario ---------------- |

  LineTracker tracker(rig::lineTrackerConfig());
  rig::Flight flight(tracker);
  const auto  schedule = events();
  const int   steps    = schedule.rbegin()->first;

  std::vector<Output>                     native;
  std::optional<mrs_msgs::TrackerCommand> last;
  std::ofstream                           scenario(scenario_file);
  scenario.precision(17);

  for (int step = 0; step < steps; step++) {

    const mrs_msgs::UavState &s = flight.state();

    std::string         event_name = "none";
    std::vector<double> n;

    if (const auto found = schedule.find(step); found != schedule.end()) {

      event_name = found->second.name;
      n          = found->second.numbers;

      if (event_name == "activate") {
        tracker.activate(std::nullopt);
      } else if (event_name == "activate_last") {
        tracker.activate(last);
      } else if (event_name == "deactivate") {
        tracker.deactivate();
      } else if (event_name == "goto") {
        mrs_msgs::Reference reference;
        reference.position.x = n.at(0);
        reference.position.y = n.at(1);
        reference.position.z = n.at(2);
        reference.heading    = n.at(3);
        tracker.setReference(reference);
      } else if (event_name == "hover") {
        tracker.hover();
      } else if (event_name == "constraints") {
        mrs_msgs::DynamicsConstraints constraints;
        constraints.horizontal_speed                = n.at(0);
        constraints.horizontal_acceleration         = n.at(1);
        constraints.vertical_ascending_speed        = n.at(2);
        constraints.vertical_ascending_acceleration = n.at(3);
        constraints.heading_speed                   = n.at(4);
        tracker.setConstraints(constraints);
      } else if (event_name == "reset_static") {
        tracker.resetStatic();
      }
    }

    // the state the tracker is updated with in this step: what the reference gets
    scenario << flight.nanos() << "," << s.pose.position.x << "," << s.pose.position.y << "," << s.pose.position.z << ","
             << 2 * std::atan2(s.pose.orientation.z, s.pose.orientation.w) << "," << s.velocity.linear.x << "," << s.velocity.linear.y << ","
             << s.velocity.linear.z << "," << event_name;
    for (const double value : n) {
      scenario << "," << value;
    }
    scenario << "\n";

    last = flight.step();
    native.push_back(outputOf(last));
  }
  scenario.close();

  // | ---------------- upstream's tracker flies the same states ---------------- |

  const std::string command = std::string(REFERENCE_EXECUTABLE) + " " + REFERENCE_PARAMETERS + " " + scenario_file + " " + output_file + " > " +
                              ::testing::TempDir() + "reference.log 2>&1";
  ASSERT_EQ(std::system(command.c_str()), 0) << command;

  const std::vector<Output> reference = readOutput(output_file);
  ASSERT_EQ(reference.size(), native.size());

  // | ------------------------- compare field by field ------------------------- |

  double largest = 0;
  int    flying  = 0;

  for (size_t step = 0; step < native.size(); step++) {

    ASSERT_EQ(native[step].has_cmd, reference[step].has_cmd) << "step " << step;

    if (!native[step].has_cmd) {
      continue;
    }

    flying++;
    EXPECT_EQ(native[step].flags, reference[step].flags) << "step " << step;

    for (size_t field = 0; field < std::size(kFields); field++) {

      const double a = native[step].fields[field];
      const double b = reference[step].fields[field];

      largest = std::max(largest, field == 0 ? 0.0 : std::abs(a - b));

      ASSERT_NEAR(a, b, field == 0 ? 0.0 : 1e-12) << "step " << step << " field " << kFields[field];
    }
  }

  std::printf("compared %zu steps, %d with a command, 12 fields each; the largest difference is %g\n", native.size(), flying, largest);
  EXPECT_GT(flying, 3000);
}

}  // namespace
