// The inputs of the performance run and of the run on the bus (test/performance.sh): the estimator, the
// tracker host and the hardware API of the UAV, in one process (Hypha has no publish command): a uav_state
// at 100 Hz of a UAV that is tilted and turned, the tracker command with it, the orientation of the
// hardware API at 50 Hz, and the switch to the FailsafeController after 1 s. The UAV integrates the
// attitude rate the host commands, as a perfect rate controller would, so the failsafe levels it. It runs
// for the seconds of its first argument. Not a test.

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>
#include <hypha/message_stamp.h>

#include <geometry_msgs/QuaternionStamped.h>
#include <mrs_msgs/HwApiAttitudeRateCmd.h>
#include <mrs_msgs/TrackerCommand.h>
#include <mrs_msgs/UavState.h>
#include <std_msgs/String.h>

#include <Eigen/Geometry>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>

using namespace hypha::literals;
using std::chrono::steady_clock;

int main(int argc, char **argv) {

  const double seconds = argc > 1 ? std::atof(argv[1]) : 20.0;

  hypha::testing::Bus node("control_probe");

  auto uav_state_out   = node.advertise<mrs_msgs::UavState>(hypha::Topic{"/uav1/estimation_manager/uav_state"});
  auto tracker_cmd_out = node.advertise<mrs_msgs::TrackerCommand>(hypha::Topic{"/uav1/control_manager/tracker_cmd"});
  auto orientation_out = node.advertise<geometry_msgs::QuaternionStamped>(hypha::Topic{"/uav1/hw_api/orientation"});
  auto switch_out      = node.advertise<std_msgs::String>(hypha::Topic{"/uav1/control_host/switch_controller"});

  // the UAV: tilted by 0.3 rad about x, 0.2 about y and turned by 1.0 rad
  Eigen::Quaterniond attitude = Eigen::AngleAxisd(1.0, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitY()) *
                                Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitX());
  Eigen::Vector3d rate = Eigen::Vector3d::Zero();

  auto rate_in = node.subscribe<mrs_msgs::HwApiAttitudeRateCmd>(hypha::Topic{"/uav1/hw_api/attitude_rate_cmd"},
                                                               [&rate](const hypha::testing::Subscriber<mrs_msgs::HwApiAttitudeRateCmd>::ConstPtr &cmd) {
                                                                 rate = Eigen::Vector3d(cmd->body_rate.x, cmd->body_rate.y, cmd->body_rate.z);
                                                               });

  const steady_clock::time_point begin = steady_clock::now();
  steady_clock::time_point       due   = begin;
  steady_clock::time_point       last  = begin;
  bool                           switched = false;
  uint64_t                       sent = 0;

  while (std::chrono::duration<double>(steady_clock::now() - begin).count() < seconds) {

    const steady_clock::time_point at      = steady_clock::now();
    const double                   elapsed = std::chrono::duration<double>(at - begin).count();

    if (at >= due) {

      // the UAV turns with the commanded rate (the body rates, in the body frame)
      const double dt = std::chrono::duration<double>(at - last).count();
      last            = at;
      if (switched) {
        const double angle = rate.norm() * dt;
        if (angle > 1e-12) {
          attitude = attitude * Eigen::Quaterniond(Eigen::AngleAxisd(angle, rate.normalized()));
          attitude.normalize();
        }
      }

      mrs_msgs::UavState state;
      state.header.frame_id     = "uav1/world_origin";
      state.header.stamp        = hypha::toRosTime(hypha::now());
      state.pose.position.z     = 2.0;
      state.pose.orientation.x  = attitude.x();
      state.pose.orientation.y  = attitude.y();
      state.pose.orientation.z  = attitude.z();
      state.pose.orientation.w  = attitude.w();
      state.velocity.angular.x  = switched ? rate.x() : 0.0;
      state.velocity.angular.y  = switched ? rate.y() : 0.0;
      state.velocity.angular.z  = switched ? rate.z() : 0.0;

      mrs_msgs::TrackerCommand command;
      command.header.frame_id = state.header.frame_id;
      command.header.stamp    = state.header.stamp;
      command.position.z      = 2.0;

      static_cast<void>(tracker_cmd_out.publish(command));
      static_cast<void>(uav_state_out.publish(state));

      if (sent % 2 == 0) {
        geometry_msgs::QuaternionStamped orientation;
        orientation.header.stamp = state.header.stamp;
        orientation.quaternion   = state.pose.orientation;
        static_cast<void>(orientation_out.publish(orientation));
      }

      due += std::chrono::milliseconds(10);
      sent++;
    }

    if (!switched && elapsed > 1.0) {
      std_msgs::String name;
      name.data = "FailsafeController";
      static_cast<void>(switch_out.publish(name));
      switched = true;
    }

    if (!node.runFor(1_ms).ok()) {
      return 1;
    }
  }

  std::cout << "sent " << sent << " uav_state\n";
  return 0;
}
