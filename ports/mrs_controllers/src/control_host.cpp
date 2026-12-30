#include <control_host/control_host.h>

#include <hypha/companions/node_state.h>

#include <hypha_log/hypha_log.h>

#include <mrs_uav_controllers/failsafe_controller.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <variant>

HYPHA_LOG_MODULE_INIT("control_host")

namespace control_host
{

namespace
{

using mrs_uav_managers::ControlOutput;
using mrs_uav_managers::Controller;
using mrs_uav_managers::Result;
using mrs_uav_managers::StepContext;

/// The controllers the host can hold, by the name its parameter file gives them. A controller added to
/// the system is one more line here and one more name in `controllers`.
std::unique_ptr<Controller> makeController(const std::string &name, const mrs_uav_managers::ControllerContext &context) {

  if (name == "FailsafeController") {
    return std::make_unique<mrs_uav_controllers::failsafe_controller::FailsafeController>(
        mrs_uav_controllers::failsafe_controller::FailsafeControllerConfig::read(hypha::config("mrs_uav_controllers.failsafe_controller")), context);
  }

  throw hypha::ConfigError("controllers: no controller is named '" + name + "'");
}

/// The default constraints of the control manager, from its table `default_constraints`.
mrs_msgs::DynamicsConstraints readConstraints(const hypha::ConfigView &config) {

  const auto positive = hypha::constraints::positive();

  mrs_msgs::DynamicsConstraints c;

  c.horizontal_speed        = config.required<double>("horizontal.speed", positive);
  c.horizontal_acceleration = config.required<double>("horizontal.acceleration", positive);
  c.horizontal_jerk         = config.required<double>("horizontal.jerk", positive);
  c.horizontal_snap         = config.required<double>("horizontal.snap", positive);

  c.vertical_ascending_speed        = config.required<double>("vertical.ascending.speed", positive);
  c.vertical_ascending_acceleration = config.required<double>("vertical.ascending.acceleration", positive);
  c.vertical_ascending_jerk         = config.required<double>("vertical.ascending.jerk", positive);
  c.vertical_ascending_snap         = config.required<double>("vertical.ascending.snap", positive);

  c.vertical_descending_speed        = config.required<double>("vertical.descending.speed", positive);
  c.vertical_descending_acceleration = config.required<double>("vertical.descending.acceleration", positive);
  c.vertical_descending_jerk         = config.required<double>("vertical.descending.jerk", positive);
  c.vertical_descending_snap         = config.required<double>("vertical.descending.snap", positive);

  c.heading_speed        = config.required<double>("heading.speed", positive);
  c.heading_acceleration = config.required<double>("heading.acceleration", positive);
  c.heading_jerk         = config.required<double>("heading.jerk", positive);
  c.heading_snap         = config.required<double>("heading.snap", positive);

  c.roll_rate  = config.required<double>("angular_speed.roll", positive);
  c.pitch_rate = config.required<double>("angular_speed.pitch", positive);
  c.yaw_rate   = config.required<double>("angular_speed.yaw", positive);

  // [deg] in the file
  c.tilt = std::numbers::pi * (config.required<double>("tilt", hypha::constraints::range(0.0, 180.0)) / 180.0);

  return c;
}

/// What the manager sends to the controller that takes over from nothing: the UAV idles at the lowest throttle.
ControlOutput initialControlOutput(const mrs_uav_managers::ControllerContext &context, double min_throttle) {

  ControlOutput output;

  output.diagnostics.total_mass            = context.mass;
  output.diagnostics.mass_difference       = 0.0;
  output.diagnostics.disturbance_estimator = false;
  output.diagnostics.controller            = "none";

  mrs_msgs::HwApiAttitudeRateCmd cmd;
  cmd.throttle          = min_throttle;
  output.control_output = cmd;

  return output;
}

/// What the controllers read of the state has to be a number: a NaN would stay in their integrators for good.
bool finite(const mrs_msgs::UavState &state) {

  const auto &p = state.pose.position;
  const auto &q = state.pose.orientation;
  const auto &v = state.velocity.linear;
  const auto &w = state.velocity.angular;

  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) && std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) &&
         std::isfinite(q.w) && std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z) && std::isfinite(w.x) && std::isfinite(w.y) &&
         std::isfinite(w.z);
}

bool finite(const mrs_msgs::HwApiAttitudeRateCmd &cmd) {

  return std::isfinite(cmd.body_rate.x) && std::isfinite(cmd.body_rate.y) && std::isfinite(cmd.body_rate.z) && std::isfinite(cmd.throttle);
}

}  // namespace

ControlHost::ControlHost() {

  const hypha::ConfigView settings = hypha::config();

  const std::vector<std::string> names = settings.required<std::vector<std::string>>("controllers");

  context_ = mrs_uav_managers::ControllerContext::read(settings);

  // the only modality this host sends is the attitude rate, the one the simulator accepts
  if (mrs_uav_controllers::common::getHighestOuput(context_.control_output_modalities) != mrs_uav_controllers::common::ATTITUDE_RATE) {
    throw hypha::ConfigError("hw_api_inputs: the host sends the attitude_rate modality only, and it must be the highest the hardware API accepts");
  }

  constraints_ = readConstraints(hypha::config("mrs_uav_managers.control_manager.default_constraints"));

  last_control_output_ = initialControlOutput(context_, hypha::config("mrs_uav_managers.control_manager.safety").required<double>("min_throttle_null_tracker", hypha::constraints::range(0.0, 1.0)));

  for (const std::string &name : names) {

    const bool duplicate = std::ranges::any_of(controllers_, [&name](const Slot &slot) { return slot.name == name; });

    if (duplicate) {
      throw hypha::ConfigError("controllers: '" + name + "' is listed twice");
    }

    controllers_.push_back({name, makeController(name, context_)});
  }

  if (controllers_.empty()) {
    throw hypha::ConfigError("controllers: no controller is listed");
  }

  // the end of upstream's initialize(): every controller has the constraints
  for (const Slot &slot : controllers_) {
    slot.controller->setConstraints(constraints_);
  }
}

void ControlHost::setup(hypha::Node &) {

  this->setTrigger(uav_state);
}

hypha::State ControlHost::step(const hypha::CycleTime &time) {

  if (hw_api_orientation.fresh()) {
    hw_api_orientation_ = hw_api_orientation.lastKnown();
  }

  if (tracker_cmd.fresh()) {
    last_tracker_cmd_ = tracker_cmd.lastKnown();
  }

  const StepContext context{time, hw_api_orientation_};

  for (const std_msgs::String &sample : switch_controller.samples()) {
    answer("switch_controller", switchController(sample.data, context));
  }

  for (const mrs_msgs::DynamicsConstraints &sample : constraints.samples()) {
    setConstraints(sample);
  }

  if (uav_state.samples().empty()) {
    silent(context);
  }

  for (const mrs_msgs::UavState &sample : uav_state.samples()) {
    control(sample, context);
  }

  publishStatus(time);
  return hypha::companions::stateOf(uav_state, "uav_state");
}

void ControlHost::answer(const std::string &command, const Result &result) {

  last_command_ = command;
  last_success_ = result.success;
  last_message_ = result.message;

  if (!result.success) {
    HYPHA_LOG_WARN("{}: {}", command, result.message);
  }
}

Result ControlHost::switchController(const std::string &controller_name, const StepContext &context) {

  if (!got_uav_state_) {
    return {false, "the controller can not be switched, missing UAV State!"};
  }

  const auto new_controller = std::ranges::find_if(controllers_, [&controller_name](const Slot &slot) { return slot.name == controller_name; });

  if (new_controller == controllers_.end()) {
    return {false, "the controller '" + controller_name + "' does not exist!"};
  }

  const size_t new_controller_idx = static_cast<size_t>(new_controller - controllers_.begin());

  if (new_controller_idx == active_controller_idx_) {
    return {true, "not switching, the controller '" + controller_name + "' is already active!"};
  }

  const Result activated = new_controller->controller->activate(last_control_output_, context);

  if (!activated.success) {
    return {false, "the controller '" + controller_name + "' was not activated: " + activated.message};
  }

  if (active_controller_idx_) {
    controllers_.at(*active_controller_idx_).controller->deactivate();
  }

  active_controller_idx_ = new_controller_idx;

  for (const Slot &slot : controllers_) {
    slot.controller->setConstraints(constraints_);
  }

  HYPHA_LOG_INFO("controller switched to '{}'", controller_name);

  return {true, "the controller '" + controller_name + "' was activated"};
}

void ControlHost::setConstraints(const mrs_msgs::DynamicsConstraints &new_constraints) {

  constraints_ = new_constraints;

  // every controller takes them, also the ones that are not active; the answer is the active controller's
  for (size_t i = 0; i < controllers_.size(); i++) {

    const Result result = controllers_.at(i).controller->setConstraints(constraints_);

    if (i == active_controller_idx_) {
      answer("constraints", result);
    }
  }
}

void ControlHost::control(const mrs_msgs::UavState &state, const StepContext &context) {

  if (!finite(state)) {
    HYPHA_LOG_ERROR_THROTTLE(1.0, "incoming 'uav_state' is not finite!!!");
    return;
  }

  uav_state_     = state;
  got_uav_state_ = true;

  updateControllers(context);
  publish(context.time);
}

/// upstream's timeoutUavState() and timerFailsafe(): the active controller flies on the last state. Right only while
/// that controller is the failsafe controller; the host does not switch to it (it has no failsafe trigger).
void ControlHost::silent(const StepContext &context) {

  if (!got_uav_state_) {
    HYPHA_LOG_WARN_THROTTLE(1.0, "no uav_state has arrived, the controllers are not updated and no output is sent");
    return;
  }

  HYPHA_LOG_WARN_THROTTLE(1.0, "no uav_state, the active controller flies on the last one");

  updateControllers(context);
  publish(context.time);
}

void ControlHost::updateControllers(const StepContext &context) {

  output_updated_ = false;

  if (!last_tracker_cmd_) {
    for (const Slot &slot : controllers_) {
      slot.controller->updateInactive(uav_state_, last_tracker_cmd_, context);
    }
    return;
  }

  ControlOutput control_output;

  for (size_t i = 0; i < controllers_.size(); i++) {

    Controller &controller = *controllers_.at(i).controller;

    if (i == active_controller_idx_) {
      control_output = controller.updateActive(uav_state_, *last_tracker_cmd_, context);
    } else {
      controller.updateInactive(uav_state_, last_tracker_cmd_, context);
    }
  }

  if (!active_controller_idx_) {
    return;
  }

  const auto *cmd = control_output.control_output ? std::get_if<mrs_msgs::HwApiAttitudeRateCmd>(&*control_output.control_output) : nullptr;

  if (cmd == nullptr || !finite(*cmd)) {
    // upstream hands the UAV to the failsafe or eland here; the host has neither
    HYPHA_LOG_ERROR_THROTTLE(1.0, "the active controller returned an invalid output");
    return;
  }

  last_control_output_ = control_output;
  output_updated_      = true;
}

void ControlHost::publish(const hypha::CycleTime &time) {

  if (!output_updated_) {
    return;
  }

  attitude_rate_cmd.send(std::get<mrs_msgs::HwApiAttitudeRateCmd>(*last_control_output_.control_output));

  mrs_msgs::ControllerDiagnostics diagnostics = last_control_output_.diagnostics;
  diagnostics.stamp.data = time.stamp;
  controller_diagnostics.send(diagnostics);
}

void ControlHost::publishStatus(const hypha::CycleTime &time) {

  control_host_msgs::HostStatus message;

  message.header.stamp    = time.stamp;
  message.header.frame_id = uav_state_.header.frame_id;

  for (const Slot &slot : controllers_) {
    message.controllers.push_back(slot.name);
  }

  if (active_controller_idx_) {
    message.active_controller = controllers_.at(*active_controller_idx_).name;
    message.controller_status = controllers_.at(*active_controller_idx_).controller->getStatus();
  }

  message.last_command = last_command_;
  message.last_success = last_success_;
  message.last_message = last_message_;

  status.send(message);
}

}  // namespace control_host
