// The rig of the controller tests: a clock that steps by 10 ms, the UAV states of a level or a tilted
// UAV, the context and the configuration of the production parameter file (as numbers), and the
// last output a controller is activated from. Nothing here starts a node.

#ifndef MRS_CONTROLLERS_TEST_CONTROLLER_RIG_H
#define MRS_CONTROLLERS_TEST_CONTROLLER_RIG_H

#include <hypha/hypha.h>
#include <hypha/message_stamp.h>

#include <mrs_msgs/TrackerCommand.h>
#include <mrs_msgs/UavState.h>
#include <mrs_uav_controllers/failsafe_controller.h>
#include <mrs_uav_managers/controller.h>

#include "reference/detailed_model.h"

#include <cmath>
#include <cstdint>
#include <optional>
#include <variant>

namespace rig {

constexpr int64_t kStart  = 20'000'000'000;
constexpr int64_t kPeriod = 10'000'000;  // 100 Hz, the rate of uav_state
constexpr double  kDt     = 0.01;

// the numbers of config/control_host.toml
constexpr double kMass   = 2.0;
constexpr double kGravity = 9.81;
constexpr int    kMotors = 4;
constexpr double kA      = 0.248316;
constexpr double kB      = 0.0;

using mrs_uav_managers::ControllerContext;
using mrs_uav_managers::ControlOutput;
using mrs_uav_managers::ControlOutputModalities;
using mrs_uav_managers::StepContext;
using mrs_uav_controllers::failsafe_controller::FailsafeControllerConfig;

inline FailsafeControllerConfig failsafeConfig() {
  return {.throttle_decrease_rate      = 0.015,
          .initial_throttle_percentage = 0.98,
          .kq                          = 3.0,
          .kw                          = 3.0,
          .descend_speed               = 1.0,
          .descend_acceleration        = 0.2};
}

inline ControlOutputModalities attitudeRateOnly() {
  ControlOutputModalities modalities;
  modalities.attitude_rate = true;
  return modalities;
}

/// The legacy throttle model of the production file (`c` absent), the UAV of mass 2 kg, and the detailed model of the tests.
inline ControllerContext context(ControlOutputModalities modalities = attitudeRateOnly(), bool with_detailed_model = true) {

  ControllerContext context;
  context.mass                      = kMass;
  context.g                         = kGravity;
  context.throttle_model            = mrs_lib::quadratic_throttle_model::motor_params_t(kMotors, kA, kB);
  context.control_output_modalities = modalities;

  if (with_detailed_model) {
    mrs_uav_managers::DetailedModelParams model;
    model.control_group_mixer = test_model::controlGroupMixer();
    model.force_torque_mixer  = Eigen::MatrixXd::Zero(4, 4);
    model.inertia             = test_model::inertia();
    model.prop_radius         = 0.15;
    model.arm_length          = 0.25;
    model.body_height         = 0.1;
    context.detailed_model_params = model;
  }

  return context;
}

/// The throttle of the legacy model for a force: what the controller must give for the weight of the UAV.
inline double hoverThrottle(double mass) {
  return std::sqrt(mass * kGravity / kMotors) * kA + kB;
}

inline hypha::CycleTime stepAt(int64_t nanos) {
  hypha::CycleTime time;
  time.now   = hypha::Time::fromNanos(nanos);
  time.stamp = hypha::toRosTime(time.now);
  return time;
}

inline geometry_msgs::Quaternion quaternion(double roll, double pitch, double yaw) {

  const double cr = std::cos(roll / 2), sr = std::sin(roll / 2);
  const double cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
  const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);

  geometry_msgs::Quaternion q;
  q.w = cr * cp * cy + sr * sp * sy;
  q.x = sr * cp * cy - cr * sp * sy;
  q.y = cr * sp * cy + sr * cp * sy;
  q.z = cr * cp * sy - sr * sp * cy;
  return q;
}

inline geometry_msgs::QuaternionStamped orientation(double roll, double pitch, double yaw) {
  geometry_msgs::QuaternionStamped message;
  message.quaternion = quaternion(roll, pitch, yaw);
  return message;
}

/// A UAV at rest with the given attitude.
inline mrs_msgs::UavState stateOf(double roll, double pitch, double yaw) {
  mrs_msgs::UavState state;
  state.header.frame_id = "uav1/world_origin";
  state.pose.position.z = 2.0;
  state.pose.orientation = quaternion(roll, pitch, yaw);
  return state;
}

inline mrs_msgs::TrackerCommand trackerCommand() {
  mrs_msgs::TrackerCommand command;
  command.header.frame_id = "uav1/world_origin";
  command.position.z = 2.0;
  return command;
}

/// What the controller that was active last has put out: an attitude rate command at 0.5 throttle.
inline ControlOutput lastOutput(bool mass_estimator = false, double mass_difference = 0.0) {

  mrs_msgs::HwApiAttitudeRateCmd cmd;
  cmd.throttle = 0.5;

  ControlOutput output;
  output.control_output                 = cmd;
  output.diagnostics.mass_estimator     = mass_estimator;
  output.diagnostics.mass_difference    = mass_difference;
  return output;
}

inline mrs_msgs::DynamicsConstraints rateLimits(double roll, double pitch, double yaw) {
  mrs_msgs::DynamicsConstraints constraints;
  constraints.roll_rate  = roll;
  constraints.pitch_rate = pitch;
  constraints.yaw_rate   = yaw;
  return constraints;
}

/// A controller driven by a clock of one step per period (or more) and a UAV whose state the test sets.
template <typename ControllerType>
class Stepper {
public:
  explicit Stepper(ControllerType &controller) : controller_(controller) {
  }

  StepContext context(std::optional<geometry_msgs::QuaternionStamped> orientation = {}) const {
    return StepContext{rig::stepAt(nanos_), std::move(orientation)};
  }

  mrs_uav_managers::Result activate(const ControlOutput &last = lastOutput(), std::optional<geometry_msgs::QuaternionStamped> orientation = {}) {
    return controller_.activate(last, context(std::move(orientation)));
  }

  /// One updateActive() at the current time; the clock moves on by `period` after it.
  ControlOutput active(const mrs_msgs::UavState &state, int64_t period = kPeriod) {
    const ControlOutput output = controller_.updateActive(state, trackerCommand(), context());
    nanos_ += period;
    return output;
  }

  void inactive(const mrs_msgs::UavState &state, int64_t period = kPeriod) {
    controller_.updateInactive(state, trackerCommand(), context());
    nanos_ += period;
  }

  int64_t nanos() const { return nanos_; }

private:
  ControllerType &controller_;
  int64_t         nanos_ = kStart;
};

/// The command of one modality inside an output (a copy: the output is usually a temporary), or a failure.
template <typename Cmd>
Cmd command(const ControlOutput &output) {
  return std::get<Cmd>(output.control_output.value());
}

inline mrs_msgs::HwApiAttitudeRateCmd attitudeRate(const ControlOutput &output) {
  return command<mrs_msgs::HwApiAttitudeRateCmd>(output);
}

}  // namespace rig

#endif
