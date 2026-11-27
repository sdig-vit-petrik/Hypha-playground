// The step of the ControlHost without a bus: hypha::testing::StepHarness runs it on the inputs the test
// sets. The parameter file is the production one (config/control_host.toml). The expected numbers are
// written out in the test (the legacy throttle model, the sine of the orientation error).

#include "controller_rig.h"

#include <hypha/testing.h>

#include <control_host/control_host.h>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <string>

namespace {

using control_host::ControlHost;

class HostStep : public ::testing::Test {
protected:
  void SetUp() override {
    configuration = std::make_unique<hypha::ConfigContext>(CONTROL_HOST_CONFIG);
    host          = std::make_unique<ControlHost>();
    harness       = std::make_unique<hypha::testing::StepHarness>(*host);
    uav           = rig::stateOf(0, 0, 0);
  }

  void TearDown() override {
    harness.reset();
    host.reset();
    configuration.reset();
  }

  /// One step with a uav_state sample (the trigger), or with the trigger gone stale (the fallback step).
  void step(bool with_state = true) {

    const hypha::CycleTime time = rig::stepAt(rig::kStart + steps * rig::kPeriod);

    if (with_state) {
      harness->deliver(host->uav_state, {uav}, time.now);
    } else {
      harness->setStale(host->uav_state);
    }

    harness->step(*host, time);
    steps++;
  }

  void sendTrackerCommand() {
    harness->set(host->tracker_cmd, rig::trackerCommand());
  }

  void sendOrientation(double heading) {
    harness->set(host->hw_api_orientation, rig::orientation(0, 0, heading));
  }

  void switchTo(const std::string &name) {
    harness->set(host->switch_controller, std::vector<std_msgs::String>{{name}});
    step();
  }

  /// The controller is active and has a tracker command: the host sends an output at every step.
  void fly(double heading = 0.0) {
    step();
    sendTrackerCommand();
    sendOrientation(heading);
    switchTo("FailsafeController");
  }

  const mrs_msgs::HwApiAttitudeRateCmd &output() const {
    const auto &sent = harness->sent(host->attitude_rate_cmd);
    EXPECT_EQ(sent.size(), 1U);
    static const mrs_msgs::HwApiAttitudeRateCmd none;
    return sent.empty() ? none : sent.front();
  }

  bool sentOutput() const {
    return !harness->sent(host->attitude_rate_cmd).empty();
  }

  control_host_msgs::HostStatus status() const {
    const auto &sent = harness->sent(host->status);
    EXPECT_EQ(sent.size(), 1U);
    return sent.empty() ? control_host_msgs::HostStatus{} : sent.front();
  }

  std::unique_ptr<hypha::ConfigContext>        configuration;
  std::unique_ptr<ControlHost>                 host;
  std::unique_ptr<hypha::testing::StepHarness> harness;
  mrs_msgs::UavState                           uav;
  int64_t                                      steps = 0;
};

constexpr double kStart = 0.98 * 0.549951;  // the throttle of the controller when it takes over: 0.98 of the hover throttle of 2 kg

// | ------------------------ switching ------------------------ |

TEST_F(HostStep, NoControllerIsActiveAtTheStartAndNoOutputGoesOut) {

  sendTrackerCommand();

  for (int i = 0; i < 20; i++) {
    step();
    EXPECT_FALSE(sentOutput());
  }

  EXPECT_EQ(status().active_controller, "");
  EXPECT_EQ(status().controllers, (std::vector<std::string>{"FailsafeController"}));
  EXPECT_FALSE(status().controller_status.active);
}

TEST_F(HostStep, AControllerIsNotSwitchedBeforeTheFirstUavState) {

  harness->set(host->switch_controller, std::vector<std_msgs::String>{{"FailsafeController"}});
  step(false);

  EXPECT_FALSE(status().last_success);
  EXPECT_EQ(status().last_command, "switch_controller");
  EXPECT_EQ(status().last_message, "the controller can not be switched, missing UAV State!");
  EXPECT_EQ(status().active_controller, "");
}

TEST_F(HostStep, AControllerThatDoesNotExistIsRefused) {

  step();
  switchTo("Se3Controller");

  EXPECT_FALSE(status().last_success);
  EXPECT_EQ(status().last_message, "the controller 'Se3Controller' does not exist!");
  EXPECT_EQ(status().active_controller, "");
}

TEST_F(HostStep, TheFailsafeControllerIsActivatedAndReportsItself) {

  step();
  switchTo("FailsafeController");

  EXPECT_TRUE(status().last_success);
  EXPECT_EQ(status().last_message, "the controller 'FailsafeController' was activated");
  EXPECT_EQ(status().active_controller, "FailsafeController");
  EXPECT_TRUE(status().controller_status.active);
}

TEST_F(HostStep, ASecondSwitchToTheActiveControllerChangesNothing) {

  step();
  switchTo("FailsafeController");
  switchTo("FailsafeController");

  EXPECT_TRUE(status().last_success);
  EXPECT_EQ(status().last_message, "not switching, the controller 'FailsafeController' is already active!");
}

// | ------------------------- the output ------------------------ |

TEST_F(HostStep, AnActiveControllerWithoutATrackerCommandSendsNothing) {

  step();
  switchTo("FailsafeController");

  for (int i = 0; i < 5; i++) {
    step();
    EXPECT_FALSE(sentOutput());
  }
  EXPECT_TRUE(status().controller_status.active);
}

TEST_F(HostStep, TheThrottleRampsDownAtTheRateOfTheFile) {

  fly();

  // the step of the switch activates the controller and updates it: the first step of the descent, 10 ms of it
  ASSERT_TRUE(sentOutput());
  ASSERT_NEAR(output().throttle, kStart - 0.015 * 0.01, 1e-5);

  // each step after it ramps down by 0.015 per second
  for (int n = 2; n <= 300; n++) {
    step();
    ASSERT_TRUE(sentOutput());
    ASSERT_NEAR(output().throttle, kStart - 0.015 * 0.01 * n, 1e-5) << "step " << n;
  }
}

TEST_F(HostStep, TheOutputIsAnAttitudeRateCommandStampedWithTheStepAndItsDiagnosticsAreSent) {

  fly();
  step();

  const hypha::CycleTime time = rig::stepAt(rig::kStart + (steps - 1) * rig::kPeriod);

  EXPECT_EQ(output().stamp, time.stamp);

  ASSERT_EQ(harness->sent(host->controller_diagnostics).size(), 1U);
  EXPECT_EQ(harness->sent(host->controller_diagnostics).front().controller, "FailsafeController");
  EXPECT_EQ(harness->sent(host->controller_diagnostics).front().stamp.data, time.stamp);
}

TEST_F(HostStep, ALevelUavAtTheHeadingOfTheHardwareApiGetsNoRate) {

  uav = rig::stateOf(0, 0, 0.8);
  fly(0.8);
  step();

  EXPECT_NEAR(output().body_rate.x, 0.0, 1e-12);
  EXPECT_NEAR(output().body_rate.y, 0.0, 1e-12);
  EXPECT_NEAR(output().body_rate.z, 0.0, 1e-12);
}

TEST_F(HostStep, TheOrientationOfTheHardwareApiGivesTheHeading) {

  fly(0.6);
  step();

  EXPECT_NEAR(output().body_rate.z, 3.0 * std::sin(0.6), 1e-12);
}

TEST_F(HostStep, WithoutAnOrientationTheHeadingIsZero) {

  uav = rig::stateOf(0, 0, 0.4);
  step();
  sendTrackerCommand();
  switchTo("FailsafeController");  // no hw_api_orientation has arrived

  EXPECT_TRUE(status().last_success);

  step();
  EXPECT_NEAR(output().body_rate.z, -3.0 * std::sin(0.4), 1e-12);
}

TEST_F(HostStep, TheDefaultConstraintsOfTheFileAreGivenToTheController) {

  uav = rig::stateOf(0.5, 0, 0);
  fly();
  step();

  // without constraints the controller would command no rotation
  EXPECT_NEAR(output().body_rate.x, -3.0 * std::sin(0.5), 1e-12);
}

TEST_F(HostStep, TheConstraintsTopicLimitsTheRatesAndIsAnswered) {

  uav = rig::stateOf(1.0, 0, 0);
  fly();

  mrs_msgs::DynamicsConstraints constraints = rig::rateLimits(0.4, 20, 10);
  harness->set(host->constraints, std::vector<mrs_msgs::DynamicsConstraints>{constraints});
  step();

  EXPECT_EQ(status().last_command, "constraints");
  EXPECT_TRUE(status().last_success);
  EXPECT_EQ(status().last_message, "constraints updated");
  EXPECT_EQ(output().body_rate.x, -0.4);
}

TEST_F(HostStep, NewConstraintsDoNotRestartTheDescent) {

  // the constraints go to every controller, active or not; the throttle of the active one goes on
  fly();
  step();
  const double before = output().throttle;

  harness->set(host->constraints, std::vector<mrs_msgs::DynamicsConstraints>{rig::rateLimits(5, 5, 5)});
  step();

  EXPECT_NEAR(output().throttle, before - 0.015 * 0.01, 1e-5);
}

// | ----------------- a state that is missing or bad ----------------- |

TEST_F(HostStep, WhenTheUavStateIsMissingTheActiveControllerFliesOnTheLastOne) {

  uav = rig::stateOf(0.3, 0, 0);
  fly();
  step();
  const double before = output().throttle;

  // the fallback step, 100 ms later than the state of the previous step; the host does not stop commanding
  step(false);

  ASSERT_TRUE(sentOutput());
  EXPECT_NEAR(output().throttle, before - 0.015 * 0.01, 1e-5);
  EXPECT_NEAR(output().body_rate.x, -3.0 * std::sin(0.3), 1e-12);
  EXPECT_TRUE(status().controller_status.active);
}

TEST_F(HostStep, WithoutAnyUavStateNothingIsUpdatedAndNothingIsSent) {

  sendTrackerCommand();
  step(false);
  step(false);

  EXPECT_FALSE(sentOutput());
  EXPECT_EQ(status().active_controller, "");
}

TEST_F(HostStep, AStateThatIsNotFiniteIsDropped) {

  fly();
  step();

  uav.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  step();
  EXPECT_FALSE(sentOutput());

  uav = rig::stateOf(0, 0, 0);
  step();
  EXPECT_TRUE(sentOutput());
}

TEST_F(HostStep, ATrackerCommandThatIsOldIsUsedAsItIs) {

  fly();
  for (int i = 0; i < 300; i++) {  // 3 s without a new command
    step();
    ASSERT_TRUE(sentOutput());
  }
}

}  // namespace
