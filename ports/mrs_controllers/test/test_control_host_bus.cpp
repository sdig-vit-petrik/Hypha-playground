// The ControlHost on the bus, in this process, on the host clock and the production parameter file:
// what a step cannot show: the output goes out when the uav_state arrives, at its rate, the inputs and
// the commands arrive on their topics, and what the hardware API's topic carries is the command.

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>
#include <hypha/message_stamp.h>

#include <control_host/control_host.h>

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <vector>

namespace {

using namespace hypha::literals;
using control_host::ControlHost;
using std::chrono::milliseconds;
using std::chrono::steady_clock;

template <typename M>
struct Collect {
  std::vector<M> *received;

  void operator()(const typename hypha::testing::Subscriber<M>::ConstPtr &message) const {
    this->received->push_back(*message);
  }
};

class HostBus : public ::testing::Test {
protected:
  void SetUp() override {
    node.emplace("control_bus", CONTROL_HOST_CONFIG);
    host = std::make_unique<ControlHost>();
    host->setup();
    const auto started = host->start();
    ASSERT_TRUE(started.has_value()) << started.error();

    uav_state_out.emplace(node->advertise<mrs_msgs::UavState>(hypha::Topic{"/uav1/estimation_manager/uav_state"}));
    tracker_cmd_out.emplace(node->advertise<mrs_msgs::TrackerCommand>(hypha::Topic{"/uav1/control_manager/tracker_cmd"}));
    orientation_out.emplace(node->advertise<geometry_msgs::QuaternionStamped>(hypha::Topic{"/uav1/hw_api/orientation"}));
    switch_out.emplace(node->advertise<std_msgs::String>(hypha::Topic{"/uav1/control_host/switch_controller"}));

    commands_in.emplace(node->subscribe<mrs_msgs::HwApiAttitudeRateCmd>(hypha::Topic{"/uav1/hw_api/attitude_rate_cmd"}, Collect<mrs_msgs::HwApiAttitudeRateCmd>{&commands}));
    status_in.emplace(node->subscribe<control_host_msgs::HostStatus>(hypha::Topic{"/uav1/control_host/status"}, Collect<control_host_msgs::HostStatus>{&statuses}));
  }

  void TearDown() override {
    status_in.reset();
    commands_in.reset();
    switch_out.reset();
    orientation_out.reset();
    tracker_cmd_out.reset();
    uav_state_out.reset();
    host.reset();
    node.reset();
  }

  /// Runs the node for `span`, sending a uav_state every 10 ms when `uav_state_running` is set, and the tracker command with it.
  void run(milliseconds span) {
    const steady_clock::time_point end = steady_clock::now() + span;
    while (steady_clock::now() < end) {
      const steady_clock::time_point at = steady_clock::now();
      if (uav_state_running && at >= due) {
        mrs_msgs::UavState state;
        state.header.frame_id    = "uav1/world_origin";
        state.header.stamp       = hypha::toRosTime(hypha::now());
        state.pose.position.z    = 2.0;
        state.pose.orientation.w = 1.0;
        static_cast<void>(uav_state_out->publish(state));
        mrs_msgs::TrackerCommand command;
        command.header.frame_id = "uav1/world_origin";
        command.header.stamp    = state.header.stamp;
        static_cast<void>(tracker_cmd_out->publish(command));
        sent_states++;
        due = at + milliseconds(10);
      }
      ASSERT_TRUE(node->runFor(1_ms).ok());
    }
  }

  void switchTo(const std::string &controller) {
    std_msgs::String name;
    name.data = controller;
    static_cast<void>(switch_out->publish(name));
  }

  void sendOrientation(double heading) {
    geometry_msgs::QuaternionStamped message;
    message.header.stamp    = hypha::toRosTime(hypha::now());
    message.quaternion.z    = std::sin(heading / 2);
    message.quaternion.w    = std::cos(heading / 2);
    static_cast<void>(orientation_out->publish(message));
  }

  std::optional<hypha::testing::Bus>                                           node;
  std::unique_ptr<ControlHost>                                         host;
  std::optional<hypha::testing::Publisher<mrs_msgs::UavState>>                  uav_state_out;
  std::optional<hypha::testing::Publisher<mrs_msgs::TrackerCommand>>            tracker_cmd_out;
  std::optional<hypha::testing::Publisher<geometry_msgs::QuaternionStamped>>    orientation_out;
  std::optional<hypha::testing::Publisher<std_msgs::String>>                    switch_out;
  std::optional<hypha::testing::Subscriber<mrs_msgs::HwApiAttitudeRateCmd>>     commands_in;
  std::optional<hypha::testing::Subscriber<control_host_msgs::HostStatus>>      status_in;
  std::vector<mrs_msgs::HwApiAttitudeRateCmd>                          commands;
  std::vector<control_host_msgs::HostStatus>                           statuses;
  bool                                                                 uav_state_running = true;
  steady_clock::time_point                                             due{};
  int                                                                  sent_states = 0;
};

TEST_F(HostBus, WithNoControllerActiveItSendsStatusForEveryUavStateAndNoCommand) {

  run(milliseconds(500));

  EXPECT_TRUE(commands.empty());
  ASSERT_FALSE(statuses.empty());
  EXPECT_EQ(statuses.back().active_controller, "");

  // a status for each uav_state: the step is triggered by it (and a fallback step now and then when the machine is loaded)
  ASSERT_GT(sent_states, 20) << "the machine was too loaded to send a state every 10 ms";
  EXPECT_GE(static_cast<int>(statuses.size()), sent_states - 5);
  EXPECT_LE(static_cast<int>(statuses.size()), sent_states + 1 + sent_states / 10);
}

TEST_F(HostBus, ACommandGoesOutForEveryUavStateOnceTheFailsafeControllerIsSwitchedOn) {

  run(milliseconds(200));
  sendOrientation(0.0);
  run(milliseconds(50));
  switchTo("FailsafeController");
  run(milliseconds(100));

  ASSERT_FALSE(statuses.empty());
  EXPECT_EQ(statuses.back().active_controller, "FailsafeController");
  EXPECT_EQ(statuses.back().last_message, "the controller 'FailsafeController' was activated");

  commands.clear();
  const int before = sent_states;
  run(milliseconds(1000));

  const int states = sent_states - before;
  ASSERT_GT(states, 30) << "the machine was too loaded to send a state every 10 ms";  // a second of them on a free machine: 100
  EXPECT_GE(static_cast<int>(commands.size()), states - 5);
  EXPECT_LE(static_cast<int>(commands.size()), states + 1 + states / 10);  // a fallback step also commands

  // the throttle goes down at 0.015 per second of the time of the steps: about 0.015 over a second
  const double fall = commands.front().throttle - commands.back().throttle;
  EXPECT_GT(fall, 0.015 * 0.3);
  EXPECT_LT(fall, 0.015 * 1.5);
}

TEST_F(HostBus, TheHeadingIsTheOrientationThatArrivedOnItsTopic) {

  sendOrientation(0.7);
  run(milliseconds(200));
  switchTo("FailsafeController");
  run(milliseconds(200));

  // the UAV state of the test is level at heading 0: the controller turns it to 0.7
  ASSERT_FALSE(commands.empty());
  EXPECT_NEAR(commands.back().body_rate.z, 3.0 * std::sin(0.7), 1e-6);
}

TEST_F(HostBus, WhenTheUavStateStopsTheFallbackStepKeepsTheCommandsGoing) {

  run(milliseconds(200));
  switchTo("FailsafeController");
  run(milliseconds(300));
  ASSERT_FALSE(commands.empty());

  uav_state_running = false;
  run(milliseconds(150));
  commands.clear();
  statuses.clear();
  run(milliseconds(1000));

  // a fallback step each 100 ms (silence_ms of the trigger), each with a command
  EXPECT_GE(commands.size(), 5U);
  EXPECT_LE(commands.size(), 12U);
  EXPECT_GE(statuses.size(), 5U);
  EXPECT_LE(statuses.size(), 12U);
}

}  // namespace
