// The reference comparison: upstream's FailsafeController, compiled unchanged against the ROS shim of the
// Hypha example examples/mrs (test/reference, a separate executable: it shares no symbol with the port),
// and this port's FailsafeController are given the same UAV states, the same events at the same steps, the
// same orientations of the hardware API and the same clock, in each of the nine output modalities. Their
// control output is compared number by number at every step. The three scenarios differ in the one
// orientation of the hardware API, which arrives before the first activation: a second orientation can not
// be given to the shim's SubscribeHandler by the step harness (the report has the finding), so each heading
// is a scenario of its own.
//
// The UAV states come from the port's controller flying a closed loop in the attitude rate modality (a UAV
// that turns with the rate it is commanded, kicked twice), so the scenario is a realistic descent with
// an irregular clock; both controllers then replay the same states in every modality, open loop.

#include "controller_rig.h"
#include "reference/output_numbers.h"

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace {

using mrs_uav_controllers::failsafe_controller::FailsafeController;
using mrs_uav_managers::ControlOutputModalities;

constexpr int kSteps = 7200;

struct Event
{
  std::string         name;
  std::vector<double> numbers;
};

/// What happens before a step: the commands of the manager, and (in `orientations`) what the hardware API sent.
const std::map<int, Event> &events() {
  static const std::map<int, Event> all = {
      {0, {"constraints", {20.0, 20.0, 10.0}}},
      {20, {"activate_without_output", {}}},  // refused
      {30, {"activate", {0.0, 0.0}}},
      {700, {"constraints", {1.0, 1.0, 0.5}}},  // limits that bite
      {1000, {"deactivate", {}}},
      {1150, {"activate", {1.0, 0.25}}},        // with the mass estimate of the last controller
      {1500, {"constraints", {20.0, 20.0, 10.0}}},
      {3000, {"deactivate", {}}},
      {3050, {"activate", {0.0, 0.0}}},
  };
  return all;
}

/// The orientation sample of the hardware API (roll, pitch, yaw), which arrives at the step 10.
constexpr int kOrientationStep = 10;

using Orientation = std::array<double, 3>;

const Orientation kOrientations[] = {{0.1, -0.05, 0.9}, {0.0, 0.2, 2.0}, {-0.1, 0.0, -2.8}};

/// A step is 10 ms, 14 ms or 6 ms, and now and then a stall of 40 ms: the clock of a host that is late and early.
int64_t periodOf(int step) {
  if (step % 211 == 210) {
    return 40'000'000;
  }
  return rig::kPeriod + ((step * 37) % 9 - 4) * 1'000'000;
}

struct Scenario
{
  std::vector<int64_t>                        nanos;
  std::vector<Eigen::Quaterniond>             attitude;
  std::vector<Eigen::Vector3d>                rate;
};

mrs_msgs::UavState stateOf(const Eigen::Quaterniond &q, const Eigen::Vector3d &w) {
  mrs_msgs::UavState state;
  state.header.frame_id     = "uav1/world_origin";
  state.pose.position.z     = 2.0;
  state.pose.orientation.x  = q.x();
  state.pose.orientation.y  = q.y();
  state.pose.orientation.z  = q.z();
  state.pose.orientation.w  = q.w();
  state.velocity.angular.x  = w.x();
  state.velocity.angular.y  = w.y();
  state.velocity.angular.z  = w.z();
  return state;
}

/// What a controller is asked in a row of the scenario, and what it answered.
struct Replay
{
  std::vector<output_numbers::Row> rows;
  std::vector<int>                 activations;
};

/// The controller driven by the rows of the scenario (the events inside the step, as the manager's services are).
class Driver {
public:
  Driver(bool ControlOutputModalities::*modality, const Orientation &sample) : sample(sample) {
    ControlOutputModalities modalities;
    modalities.*modality = true;
    controller = std::make_unique<FailsafeController>(rig::failsafeConfig(), rig::context(modalities));
  }

  /// One step of row `step` of the scenario.
  void step(int step, const mrs_msgs::UavState &state, int64_t nanos, rig::ControlOutput *closed_loop_output = nullptr) {

    if (step == kOrientationStep) {
      orientation = rig::orientation(sample[0], sample[1], sample[2]);
    }

    const rig::StepContext context{rig::stepAt(nanos), orientation};

    int activation = -1;

    if (const auto found = events().find(step); found != events().end()) {

      const std::string &name = found->second.name;
      const auto        &n    = found->second.numbers;

      if (name == "activate" || name == "activate_without_output") {

        rig::ControlOutput last;

        if (name == "activate") {
          last = rig::lastOutput(n.at(0) != 0.0, n.at(1));
        }

        const bool success = controller->activate(last, context).success;
        activation         = success ? 1 : 0;
        active             = success;

      } else if (name == "deactivate") {
        controller->deactivate();
        active = false;
      } else if (name == "constraints") {
        controller->setConstraints(rig::rateLimits(n.at(0), n.at(1), n.at(2)));
      }
    }

    rig::ControlOutput output;

    if (active) {
      output = controller->updateActive(state, rig::trackerCommand(), context);
    } else {
      controller->updateInactive(state, rig::trackerCommand(), context);
    }

    replay.rows.push_back(output_numbers::rowOf(output));
    replay.activations.push_back(activation);

    if (closed_loop_output) {
      *closed_loop_output = output;
    }
  }

  Orientation                                     sample;
  std::unique_ptr<FailsafeController>             controller;
  std::optional<geometry_msgs::QuaternionStamped> orientation;
  bool                                            active = false;
  Replay                                          replay;
};

/// The UAV and the clock of the scenario, and the rows of the file the reference reads.
Scenario flyAndWrite(const std::string &scenario_file, const Orientation &sample) {

  Scenario scenario;

  Driver driver(&ControlOutputModalities::attitude_rate, sample);

  // tilted and turned; kicked at steps 2000 and 5000 by a rotation about a fixed axis
  Eigen::Quaterniond attitude = Eigen::AngleAxisd(0.9, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitY()) *
                                Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitX());
  Eigen::Vector3d rate = Eigen::Vector3d::Zero();
  int64_t         nanos = rig::kStart;

  std::ofstream file(scenario_file);
  file.precision(17);

  for (int step = 0; step < kSteps; step++) {

    if (step == 2000 || step == 5000) {
      attitude = attitude * Eigen::Quaterniond(Eigen::AngleAxisd(0.9, Eigen::Vector3d(1, 2, -1).normalized()));
    }

    scenario.nanos.push_back(nanos);
    scenario.attitude.push_back(attitude);
    scenario.rate.push_back(rate);

    // the row: time, state, the orientation that arrives, the event
    file << nanos << "," << attitude.x() << "," << attitude.y() << "," << attitude.z() << "," << attitude.w() << "," << rate.x() << "," << rate.y() << ","
         << rate.z() << ",";

    if (step == kOrientationStep) {
      const auto q = rig::quaternion(sample[0], sample[1], sample[2]);
      file << "1," << q.x << "," << q.y << "," << q.z << "," << q.w << ",";
    } else {
      file << "0,0,0,0,1,";
    }

    if (const auto found = events().find(step); found != events().end()) {
      file << found->second.name;
      for (const double value : found->second.numbers) {
        file << "," << value;
      }
    } else {
      file << "none";
    }
    file << "\n";

    rig::ControlOutput output;
    driver.step(step, stateOf(attitude, rate), nanos, &output);

    // the UAV turns with the rate it was commanded (a perfect rate controller), for the length of the next step
    nanos += periodOf(step);
    rate = Eigen::Vector3d::Zero();
    if (output.control_output) {
      const auto &cmd = rig::attitudeRate(output);
      rate            = Eigen::Vector3d(cmd.body_rate.x, cmd.body_rate.y, cmd.body_rate.z);
    }
    const double dt    = static_cast<double>(periodOf(step)) * 1e-9;
    const double angle = rate.norm() * dt;
    if (angle > 1e-12) {
      attitude = attitude * Eigen::Quaterniond(Eigen::AngleAxisd(angle, rate.normalized()));
      attitude.normalize();
    }
  }

  return scenario;
}

Replay replayOf(const Scenario &scenario, bool ControlOutputModalities::*modality, const Orientation &sample) {

  Driver driver(modality, sample);

  for (int step = 0; step < kSteps; step++) {
    driver.step(step, stateOf(scenario.attitude[step], scenario.rate[step]), scenario.nanos[step]);
  }

  return driver.replay;
}

/// The output of the reference executable: step, activation, has_output, modality, controller, numbers.
Replay readReference(const std::string &path) {

  Replay       replay;
  std::ifstream file(path);
  std::string  line;

  while (std::getline(file, line)) {

    std::stringstream fields(line);
    std::string       field;
    output_numbers::Row row;

    std::getline(fields, field, ',');  // the step
    std::getline(fields, field, ',');
    replay.activations.push_back(std::stoi(field));
    std::getline(fields, field, ',');
    row.has_output = field == "1";
    std::getline(fields, field, ',');
    row.modality = std::stoul(field);
    std::getline(fields, row.controller, ',');
    while (std::getline(fields, field, ',')) {
      row.numbers.push_back(std::stod(field));
    }
    replay.rows.push_back(row);
  }

  return replay;
}

const struct
{
  const char *name;
  bool ControlOutputModalities::*flag;
} kModalities[] = {{"actuators", &ControlOutputModalities::actuators},
                   {"control_group", &ControlOutputModalities::control_group},
                   {"attitude_rate", &ControlOutputModalities::attitude_rate},
                   {"attitude", &ControlOutputModalities::attitude},
                   {"acceleration_hdg_rate", &ControlOutputModalities::acceleration_hdg_rate},
                   {"acceleration_hdg", &ControlOutputModalities::acceleration_hdg},
                   {"velocity_hdg_rate", &ControlOutputModalities::velocity_hdg_rate},
                   {"velocity_hdg", &ControlOutputModalities::velocity_hdg},
                   {"position", &ControlOutputModalities::position}};

TEST(ReferenceComparison, TheControllerOfThePortAndUpstreamsControllerGiveTheSameOutputAtEveryStepInEveryModality) {

  double largest     = 0;
  size_t compared    = 0;
  size_t numbers     = 0;
  size_t with_output = 0;
  std::string where_largest = "nowhere";

  for (size_t variant = 0; variant < std::size(kOrientations); variant++) {

    const Orientation &sample        = kOrientations[variant];
    const std::string  scenario_file = std::string(::testing::TempDir()) + "failsafe_scenario_" + std::to_string(variant) + ".csv";
    const Scenario     scenario      = flyAndWrite(scenario_file, sample);

    for (const auto &[name, flag] : kModalities) {

      const std::string output_file = std::string(::testing::TempDir()) + "failsafe_reference_" + name + ".csv";
      const std::string command     = std::string(REFERENCE_EXECUTABLE) + " " + REFERENCE_PARAMETERS + " " + name + " " + scenario_file + " " + output_file +
                                  " > " + ::testing::TempDir() + "failsafe_reference.log 2>&1";

      ASSERT_EQ(std::system(command.c_str()), 0) << command;

      const Replay reference = readReference(output_file);
      const Replay native    = replayOf(scenario, flag, sample);

      ASSERT_EQ(reference.rows.size(), native.rows.size()) << name;

      for (size_t step = 0; step < native.rows.size(); step++) {

        const auto &a = native.rows[step];
        const auto &b = reference.rows[step];

        const std::string where = std::string(name) + " heading " + std::to_string(sample[2]) + " step " + std::to_string(step);

        ASSERT_EQ(native.activations[step], reference.activations[step]) << where << ": the answer to the activation";
        ASSERT_EQ(a.has_output, b.has_output) << where;
        ASSERT_EQ(a.controller, b.controller) << where;
        ASSERT_EQ(a.modality, b.modality) << where;
        ASSERT_EQ(a.numbers.size(), b.numbers.size()) << where;

        compared++;
        with_output += a.has_output ? 1 : 0;

        for (size_t i = 0; i < a.numbers.size(); i++) {
          // the first number is the stamp, in ns: it must be exactly the same
          if (i != 0 && std::abs(a.numbers[i] - b.numbers[i]) > largest) {
            largest = std::abs(a.numbers[i] - b.numbers[i]);
            where_largest = where + " number " + std::to_string(i) + ": " + std::to_string(a.numbers[i]) + " against " + std::to_string(b.numbers[i]);
          }
          numbers++;
          ASSERT_NEAR(a.numbers[i], b.numbers[i], i == 0 ? 0.0 : 1e-12) << where << " number " << i;
        }
      }
    }
  }

  std::printf("compared %zu steps (3 headings, 9 modalities, %d steps each), %zu with an output, %zu numbers; the largest difference is %g (%s)\n", compared,
              kSteps, with_output, numbers, largest, where_largest.c_str());

  // every modality but the position one has an output while the controller is active, in about 7000 of the 7200 steps
  EXPECT_GT(with_output, 3U * 8 * 6500);
}

}  // namespace
