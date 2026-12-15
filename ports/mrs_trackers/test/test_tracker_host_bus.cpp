// The TrackerHost on the bus, in this process, on the host clock and the production parameter file:
// what a step cannot show: the commands go out when the uav_state arrives, at its rate, and the
// commands of the operator arrive on their topics.

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>
#include <hypha/message_stamp.h>

#include <tracker_host/tracker_host.h>

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

namespace {

using namespace hypha::literals;
using std::chrono::milliseconds;
using std::chrono::steady_clock;
using tracker_host::TrackerHost;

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
    node.emplace("tracker_bus", TRACKER_HOST_CONFIG);
    host = std::make_unique<TrackerHost>();
    host->setup();
    const auto started = host->start();
    ASSERT_TRUE(started.has_value()) << started.error();

    uav_state_out.emplace(node->advertise<mrs_msgs::UavState>(hypha::Topic{"/uav1/estimation_manager/uav_state"}));
    switch_out.emplace(node->advertise<std_msgs::String>(hypha::Topic{"/uav1/tracker_host/switch_tracker"}));
    goto_out.emplace(node->advertise<mrs_msgs::Reference>(hypha::Topic{"/uav1/tracker_host/goto_reference"}));

    commands_in.emplace(node->subscribe<mrs_msgs::TrackerCommand>(hypha::Topic{"/uav1/control_manager/tracker_cmd"}, Collect<mrs_msgs::TrackerCommand>{&commands}));
    status_in.emplace(node->subscribe<tracker_host_msgs::HostStatus>(hypha::Topic{"/uav1/tracker_host/status"}, Collect<tracker_host_msgs::HostStatus>{&statuses}));
  }

  void TearDown() override {
    status_in.reset();
    commands_in.reset();
    goto_out.reset();
    switch_out.reset();
    uav_state_out.reset();
    host.reset();
    node.reset();
  }

  /// Runs the node for `span`, sending a uav_state every 10 ms when `uav_state_running` is set.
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
        sent_states++;
        due = at + milliseconds(10);
      }
      ASSERT_TRUE(node->runFor(1_ms).ok());
    }
  }

  void send(const std::string &tracker) {
    std_msgs::String name;
    name.data = tracker;
    static_cast<void>(switch_out->publish(name));
  }

  std::optional<hypha::testing::Bus>                                node;
  std::unique_ptr<TrackerHost>                              host;
  std::optional<hypha::testing::Publisher<mrs_msgs::UavState>>       uav_state_out;
  std::optional<hypha::testing::Publisher<std_msgs::String>>         switch_out;
  std::optional<hypha::testing::Publisher<mrs_msgs::Reference>>      goto_out;
  std::optional<hypha::testing::Subscriber<mrs_msgs::TrackerCommand>> commands_in;
  std::optional<hypha::testing::Subscriber<tracker_host_msgs::HostStatus>> status_in;
  std::vector<mrs_msgs::TrackerCommand>                     commands;
  std::vector<tracker_host_msgs::HostStatus>                statuses;
  bool                                                      uav_state_running = true;
  steady_clock::time_point                                  due{};
  int                                                       sent_states = 0;
};

TEST_F(HostBus, WithTheNullTrackerActiveItSendsStatusForEveryUavStateAndNoCommand) {

  run(milliseconds(500));

  EXPECT_TRUE(commands.empty());
  ASSERT_FALSE(statuses.empty());
  EXPECT_EQ(statuses.back().active_tracker, "NullTracker");
  // a status for each uav_state: the step is triggered by it
  EXPECT_GE(statuses.size(), static_cast<size_t>(sent_states) - 5);
  EXPECT_LE(statuses.size(), static_cast<size_t>(sent_states) + 1);
}

TEST_F(HostBus, ACommandGoesOutForEveryUavStateOnceTheLineTrackerIsSwitchedOn) {

  run(milliseconds(200));
  send("LineTracker");
  run(milliseconds(100));

  ASSERT_FALSE(statuses.empty());
  EXPECT_EQ(statuses.back().active_tracker, "LineTracker");
  EXPECT_EQ(statuses.back().last_message, "the tracker 'LineTracker' was activated");

  commands.clear();
  const int before = sent_states;
  run(milliseconds(1000));

  const int states = sent_states - before;
  EXPECT_GT(states, 50);  // the test sends one every 10 ms of a host that may be loaded
  EXPECT_GE(commands.size(), static_cast<size_t>(states) - 5);
  EXPECT_LE(commands.size(), static_cast<size_t>(states) + 1);
  EXPECT_EQ(commands.back().header.frame_id, "uav1/world_origin");
}

TEST_F(HostBus, AGotoOnItsTopicMovesTheReference) {

  run(milliseconds(200));
  send("LineTracker");
  run(milliseconds(100));

  mrs_msgs::Reference reference;
  reference.position.x = 10.0;
  reference.position.z = 2.0;
  static_cast<void>(goto_out->publish(reference));
  commands.clear();
  run(milliseconds(1500));

  ASSERT_FALSE(commands.empty());
  EXPECT_EQ(statuses.back().last_command, "goto");
  EXPECT_TRUE(statuses.back().last_success);
  // the UAV state stays where it is, so the tracker keeps its own reference: it has moved by about 1/2 a t^2
  EXPECT_GT(commands.back().position.x, 0.5);
  EXPECT_LE(std::hypot(commands.back().velocity.x, commands.back().velocity.y), 3.0 + 1e-9);
}

TEST_F(HostBus, WhenTheUavStateStopsTheCommandsStopAndTheStatusGoesOnFromTheFallbackStep) {

  run(milliseconds(200));
  send("LineTracker");
  run(milliseconds(300));
  ASSERT_FALSE(commands.empty());

  uav_state_running = false;
  run(milliseconds(150));
  commands.clear();
  statuses.clear();
  run(milliseconds(1000));

  EXPECT_TRUE(commands.empty());
  // a fallback step each 100 ms (silence_ms of the trigger)
  EXPECT_GE(statuses.size(), 5U);
  EXPECT_LE(statuses.size(), 12U);
}

}  // namespace
