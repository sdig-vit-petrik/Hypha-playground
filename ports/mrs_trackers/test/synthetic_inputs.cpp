// The inputs of the performance run and of the run on the bus (test/performance.sh): a UAV that is
// where the last tracker_cmd put it, sending uav_state at 100 Hz, the way the estimation manager would
// (Hypha has no publish command). It switches to the LineTracker after 1 s, sends a goto after 2 s and
// the second after 12 s, and runs for the seconds of its first argument. Not a test.

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>
#include <hypha/message_stamp.h>

#include <mrs_msgs/Reference.h>
#include <mrs_msgs/TrackerCommand.h>
#include <mrs_msgs/UavState.h>
#include <std_msgs/String.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>

using namespace hypha::literals;
using std::chrono::steady_clock;

int main(int argc, char **argv) {

  const double seconds = argc > 1 ? std::atof(argv[1]) : 20.0;

  hypha::testing::Bus node("tracker_probe");

  auto uav_state_out = node.advertise<mrs_msgs::UavState>(hypha::Topic{"/uav1/estimation_manager/uav_state"});
  auto switch_out    = node.advertise<std_msgs::String>(hypha::Topic{"/uav1/tracker_host/switch_tracker"});
  auto goto_out      = node.advertise<mrs_msgs::Reference>(hypha::Topic{"/uav1/tracker_host/goto_reference"});

  mrs_msgs::UavState state;
  state.header.frame_id    = "uav1/world_origin";
  state.pose.position.z    = 2.0;
  state.pose.orientation.w = 1.0;

  const auto follow = [&state](const hypha::testing::Subscriber<mrs_msgs::TrackerCommand>::ConstPtr &cmd) {
    state.pose.position.x    = cmd->position.x;
    state.pose.position.y    = cmd->position.y;
    state.pose.position.z    = cmd->position.z;
    state.pose.orientation.z = std::sin(cmd->heading / 2);
    state.pose.orientation.w = std::cos(cmd->heading / 2);
    state.velocity.linear.x  = cmd->velocity.x;
    state.velocity.linear.y  = cmd->velocity.y;
    state.velocity.linear.z  = cmd->velocity.z;
  };
  auto cmd_in = node.subscribe<mrs_msgs::TrackerCommand>(hypha::Topic{"/uav1/control_manager/tracker_cmd"}, follow);

  const steady_clock::time_point begin = steady_clock::now();
  steady_clock::time_point       due   = begin;
  int                            phase = 0;
  uint64_t                       sent  = 0;

  while (std::chrono::duration<double>(steady_clock::now() - begin).count() < seconds) {

    const steady_clock::time_point at      = steady_clock::now();
    const double                   elapsed = std::chrono::duration<double>(at - begin).count();

    if (at >= due) {
      state.header.stamp = hypha::toRosTime(hypha::now());
      static_cast<void>(uav_state_out.publish(state));
      due += std::chrono::milliseconds(10);
      sent++;
    }

    if (phase == 0 && elapsed > 1.0) {
      std_msgs::String name;
      name.data = "LineTracker";
      static_cast<void>(switch_out.publish(name));
      phase = 1;
    }

    if ((phase == 1 && elapsed > 2.0) || (phase == 2 && elapsed > 12.0)) {
      mrs_msgs::Reference reference;
      reference.position.x = phase == 1 ? 10.0 : 0.0;
      reference.position.y = phase == 1 ? 5.0 : 0.0;
      reference.position.z = 3.0;
      reference.heading    = phase == 1 ? 1.0 : 0.0;
      static_cast<void>(goto_out.publish(reference));
      phase++;
    }

    if (!node.runFor(1_ms).ok()) {
      return 1;
    }
  }

  std::cout << "sent " << sent << " uav_state\n";
  return 0;
}
