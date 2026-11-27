// The step of the TrackerHost without a bus: hypha::testing::StepHarness runs it on the inputs the
// test sets. The parameter file is the production one (config/tracker_host.toml). The UAV follows
// the commands, as in the tests of the trackers, so a flight can be driven through the host.

#include "tracker_rig.h"

#include <hypha/testing.h>

#include <tracker_host/tracker_host.h>

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <string>

namespace {

using tracker_host::TrackerHost;

constexpr int64_t kStart = 20'000'000'000;

class HostStep : public ::testing::Test {
protected:
  void SetUp() override {
    configuration = std::make_unique<hypha::ConfigContext>(TRACKER_HOST_CONFIG);
    host          = std::make_unique<TrackerHost>();
    harness       = std::make_unique<hypha::testing::StepHarness>(*host);
    uav           = rig::stateOf(0, 0, 2, 0);
  }

  void TearDown() override {
    harness.reset();
    host.reset();
    configuration.reset();
  }

  /// One step with a uav_state sample (the trigger) and the commands of `commands`; the UAV follows the command.
  void step(bool with_state = true) {

    const hypha::CycleTime time = rig::stepAt(kStart + steps * rig::kPeriod);

    if (with_state) {
      harness->deliver(host->uav_state, {uav}, time.now);
    } else {
      harness->setStale(host->uav_state);
    }

    harness->step(*host, time);
    steps++;

    last_cmd = harness->sent(host->tracker_cmd).empty() ? std::nullopt : std::optional(harness->sent(host->tracker_cmd).front());

    if (last_cmd) {
      uav = rig::stateOf(last_cmd->position.x, last_cmd->position.y, last_cmd->position.z, last_cmd->heading, last_cmd->velocity.x, last_cmd->velocity.y,
                         last_cmd->velocity.z);
    }
  }

  tracker_host_msgs::HostStatus status() const {
    const auto &sent = harness->sent(host->status);
    EXPECT_EQ(sent.size(), 1U);
    return sent.empty() ? tracker_host_msgs::HostStatus{} : sent.front();
  }

  void command(std::vector<mrs_msgs::Reference> references = {}, std::vector<std::string> trackers = {}, int hovers = 0,
               std::vector<mrs_msgs::DynamicsConstraints> constraints = {}) {

    if (!references.empty()) {
      harness->set(host->goto_reference, references);
    }
    if (!trackers.empty()) {
      std::vector<std_msgs::String> names;
      for (const std::string &name : trackers) {
        names.push_back({name});
      }
      harness->set(host->switch_tracker, names);
    }
    if (hovers > 0) {
      harness->set(host->hover, std::vector<std_msgs::Empty>(static_cast<size_t>(hovers)));
    }
    if (!constraints.empty()) {
      harness->set(host->constraints, constraints);
    }
  }

  void switchTo(const std::string &name) {
    command({}, {name});
    step();
  }

  static mrs_msgs::Reference reference(double x, double y, double z, double heading) {
    mrs_msgs::Reference reference;
    reference.position.x = x;
    reference.position.y = y;
    reference.position.z = z;
    reference.heading    = heading;
    return reference;
  }

  std::unique_ptr<hypha::ConfigContext>        configuration;
  std::unique_ptr<TrackerHost>                 host;
  std::unique_ptr<hypha::testing::StepHarness> harness;
  mrs_msgs::UavState                           uav;
  std::optional<mrs_msgs::TrackerCommand>      last_cmd;
  int64_t                                      steps = 0;
};

// | ------------------------- null tracker ------------------------ |

TEST_F(HostStep, TheNullTrackerIsActiveAtTheStartAndSendsNoCommand) {

  for (int i = 0; i < 20; i++) {
    step();
    EXPECT_FALSE(last_cmd.has_value());
  }

  EXPECT_EQ(status().active_tracker, "NullTracker");
  EXPECT_TRUE(status().tracker_status.active);
  EXPECT_EQ(status().trackers, (std::vector<std::string>{"NullTracker", "LineTracker"}));
}

TEST_F(HostStep, AGotoWhileTheNullTrackerIsActiveIsRefused) {

  step();
  command({reference(5, 0, 2, 0)});
  step();

  EXPECT_FALSE(status().last_success);
  EXPECT_EQ(status().last_command, "goto");
  EXPECT_EQ(status().last_message, "setReference() is not implemented by this tracker");
  EXPECT_FALSE(last_cmd.has_value());
}

// | ----------------------- switching trackers ---------------------- |

TEST_F(HostStep, ATrackerIsNotSwitchedBeforeTheFirstUavState) {

  command({}, {"LineTracker"});
  step(false);

  EXPECT_FALSE(status().last_success);
  EXPECT_EQ(status().last_message, "the tracker can not be switched, missing UAV State!");
  EXPECT_EQ(status().active_tracker, "NullTracker");
}

TEST_F(HostStep, TheSwitchAnswersForAnUnknownTrackerAndForTheActiveOne) {

  step();

  switchTo("NoSuchTracker");
  EXPECT_FALSE(status().last_success);
  EXPECT_EQ(status().last_message, "the tracker 'NoSuchTracker' does not exist!");

  switchTo("NullTracker");
  EXPECT_TRUE(status().last_success);
  EXPECT_EQ(status().last_message, "not switching, the tracker 'NullTracker' is already active!");
  EXPECT_EQ(status().active_tracker, "NullTracker");
}

TEST_F(HostStep, SwitchingToTheLineTrackerStartsItsCommandsFromTheUavState) {

  step();
  switchTo("LineTracker");

  EXPECT_TRUE(status().last_success);
  EXPECT_EQ(status().last_message, "the tracker 'LineTracker' was activated");
  EXPECT_EQ(status().active_tracker, "LineTracker");
  EXPECT_TRUE(status().tracker_status.active);

  // a command in the step after the switch, where the UAV is
  step();
  ASSERT_TRUE(last_cmd.has_value());
  EXPECT_DOUBLE_EQ(last_cmd->position.z, 2.0);
  EXPECT_EQ(last_cmd->header.frame_id, "uav1/world_origin");
}

TEST_F(HostStep, TheCommandIsStampedWithTheStepAndSentOnceForEveryUavState) {

  step();
  switchTo("LineTracker");

  for (int i = 0; i < 10; i++) {
    step();
    ASSERT_EQ(harness->sent(host->tracker_cmd).size(), 1U);
    const int64_t nanos = kStart + (steps - 1) * rig::kPeriod;
    EXPECT_EQ(last_cmd->header.stamp.secs, nanos / 1'000'000'000);
    EXPECT_EQ(last_cmd->header.stamp.nsecs, nanos % 1'000'000'000);
  }
}

TEST_F(HostStep, SwitchingBackToTheNullTrackerStopsTheCommandsAndTheNextActivationStartsFromTheUav) {

  step();
  switchTo("LineTracker");
  command({reference(30, 0, 2, 0)});
  for (int i = 0; i < 300; i++) {
    step();
  }
  ASSERT_TRUE(last_cmd.has_value());
  EXPECT_GT(last_cmd->position.x, 1.0);

  switchTo("NullTracker");
  EXPECT_EQ(status().active_tracker, "NullTracker");
  EXPECT_FALSE(last_cmd.has_value());

  // the UAV stopped where it was; the line tracker, activated without a command, starts from the state, not from its old reference.
  // It creeps by a millimetre first: upstream keeps have_goal_ across a deactivation, so its first loop accelerates toward the goal
  // it has just set at the state (see the report).
  uav = rig::stateOf(-4, 3, 2, 0);
  step();
  switchTo("LineTracker");
  step();
  ASSERT_TRUE(last_cmd.has_value());
  EXPECT_NEAR(last_cmd->position.x, -4.0, 1e-3);
  EXPECT_NEAR(last_cmd->position.y, 3.0, 1e-3);
  EXPECT_LE(rig::horizontalSpeed(*last_cmd), 0.02);

  for (int i = 0; i < 200; i++) {
    step();
  }
  EXPECT_DOUBLE_EQ(last_cmd->position.x, -4.0);
  EXPECT_DOUBLE_EQ(rig::horizontalSpeed(*last_cmd), 0.0);
}

// | ---------------------------- flying ---------------------------- |

TEST_F(HostStep, AGotoOnATopicIsFlownToTheGoalWithinTheLimitsOfTheFile) {

  step();
  switchTo("LineTracker");

  command({reference(6, 3, 3, 1.0)});
  step();
  EXPECT_TRUE(status().last_success);
  EXPECT_EQ(status().last_message, "reference set");
  EXPECT_EQ(status().tracker_status.state, mrs_msgs::TrackerStatus::STATE_REFERENCE);
  EXPECT_TRUE(status().tracker_status.have_goal);

  std::optional<mrs_msgs::TrackerCommand> before;
  for (int i = 0; i < 3000; i++) {
    step();
    ASSERT_TRUE(last_cmd.has_value());
    EXPECT_LE(rig::horizontalSpeed(*last_cmd), 3.0 + 1e-9);
    EXPECT_LE(std::abs(last_cmd->velocity.z), 1.0 + 1e-9);
    if (before) {
      EXPECT_LE(std::abs(last_cmd->velocity.x - before->velocity.x), 1.0 * rig::kDt + 1e-9);
    }
    before = last_cmd;
  }

  EXPECT_DOUBLE_EQ(last_cmd->position.x, 6.0);
  EXPECT_DOUBLE_EQ(last_cmd->position.y, 3.0);
  EXPECT_DOUBLE_EQ(last_cmd->position.z, 3.0);
  EXPECT_DOUBLE_EQ(last_cmd->heading, 1.0);
  EXPECT_EQ(status().tracker_status.state, mrs_msgs::TrackerStatus::STATE_IDLE);
}

TEST_F(HostStep, ANewGotoInFlightIsTakenAtTheNextStep) {

  step();
  switchTo("LineTracker");
  command({reference(40, 0, 2, 0)});
  for (int i = 0; i < 500; i++) {
    step();
  }
  ASSERT_GT(rig::horizontalSpeed(*last_cmd), 2.0);

  command({reference(0, 0, 2, 0)});
  step();
  EXPECT_EQ(status().last_message, "reference set");
  // the reference brakes: the speed is lower at once
  EXPECT_LT(rig::horizontalSpeed(*last_cmd), 3.0);
}

TEST_F(HostStep, HoverStopsTheReference) {

  step();
  switchTo("LineTracker");
  command({reference(40, 0, 2, 0)});
  for (int i = 0; i < 500; i++) {
    step();
  }

  command({}, {}, 1);
  step();
  EXPECT_EQ(status().last_command, "hover");
  EXPECT_EQ(status().last_message, "hover initiated");

  for (int i = 0; i < 600; i++) {
    step();
  }
  EXPECT_DOUBLE_EQ(rig::horizontalSpeed(*last_cmd), 0.0);
  EXPECT_EQ(status().tracker_status.state, mrs_msgs::TrackerStatus::STATE_IDLE);
}

TEST_F(HostStep, TheConstraintsOnATopicOverrideTheFile) {

  step();
  switchTo("LineTracker");

  mrs_msgs::DynamicsConstraints constraints;
  constraints.horizontal_speed                = 1.0;
  constraints.horizontal_acceleration         = 0.5;
  constraints.vertical_ascending_speed        = 0.5;
  constraints.vertical_ascending_acceleration = 0.5;
  constraints.heading_speed                   = 0.5;
  command({}, {}, 0, {constraints});
  step();
  EXPECT_EQ(status().last_command, "constraints");
  EXPECT_TRUE(status().last_success);
  EXPECT_EQ(status().last_message, "constraints updated");

  command({reference(30, 0, 2, 0)});
  double top = 0;
  for (int i = 0; i < 1500; i++) {
    step();
    top = std::max(top, rig::horizontalSpeed(*last_cmd));
  }
  EXPECT_NEAR(top, 1.0, 1e-9);
}

TEST_F(HostStep, ConstraintsThatAreNotUsableAreRefusedByTheActiveTracker) {

  step();
  switchTo("LineTracker");

  command({}, {}, 0, {mrs_msgs::DynamicsConstraints{}});
  step();
  EXPECT_FALSE(status().last_success);
  EXPECT_EQ(status().last_command, "constraints");
}

TEST_F(HostStep, AGotoThatIsNotANumberIsRefused) {

  step();
  switchTo("LineTracker");

  command({reference(std::nan(""), 0, 2, 0)});
  step();
  EXPECT_FALSE(status().last_success);
  EXPECT_EQ(status().last_message, "the reference is not valid");
}

// | ------------------- stale and never-arrived input ------------------- |

TEST_F(HostStep, WithoutAUavStateTheTrackersAreNotUpdatedAndNoCommandIsSent) {

  // never arrived: the fallback step of a trigger that has not fired
  harness->setNeverArrived(host->uav_state);
  harness->step(*host, rig::stepAt(kStart));

  EXPECT_TRUE(harness->sent(host->tracker_cmd).empty());
  ASSERT_EQ(harness->sent(host->status).size(), 1U);
  EXPECT_EQ(host->uav_state.verdict(), hypha::InputVerdict::NeverArrived);
}

TEST_F(HostStep, AUavStateThatWentStaleStopsTheCommandsAndTheyResumeWithTheNext) {

  step();
  switchTo("LineTracker");
  command({reference(20, 0, 2, 0)});
  for (int i = 0; i < 50; i++) {
    step();
  }
  ASSERT_TRUE(last_cmd.has_value());
  const double before = last_cmd->position.x;

  for (int i = 0; i < 5; i++) {
    step(false);
    EXPECT_FALSE(last_cmd.has_value());
    EXPECT_EQ(host->uav_state.verdict(), hypha::InputVerdict::Stale);
    EXPECT_EQ(harness->sent(host->status).size(), 1U);
  }

  // the timer of upstream went on meanwhile: the reference is five periods further, not where it was
  step();
  ASSERT_TRUE(last_cmd.has_value());
  EXPECT_GT(last_cmd->position.x, before);
  EXPECT_LE(rig::horizontalSpeed(*last_cmd), 3.0 + 1e-9);
}

TEST_F(HostStep, AUavStateThatIsNotFiniteIsDroppedAndTheNextOneIsUsed) {

  step();
  switchTo("LineTracker");
  step();

  uav.pose.position.x = std::nan("");
  step();
  EXPECT_FALSE(last_cmd.has_value());

  uav = rig::stateOf(1, 1, 2, 0);
  step();
  ASSERT_TRUE(last_cmd.has_value());
  EXPECT_TRUE(std::isfinite(last_cmd->position.x));
}

}  // namespace
