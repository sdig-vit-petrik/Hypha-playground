#include <tracker_host/tracker_host.h>

#include <hypha/companions/node_state.h>

#include <hypha_log/hypha_log.h>

#include <mrs_uav_managers/null_tracker.h>
#include <mrs_uav_trackers/line_tracker.h>

#include <algorithm>
#include <cmath>

HYPHA_LOG_MODULE_INIT("tracker_host")

namespace tracker_host
{

namespace
{

using mrs_uav_managers::Result;
using mrs_uav_managers::Tracker;

/// The trackers the host can hold, by the name its parameter file gives them. A tracker added to
/// the system is one more line here and one more name in `trackers`.
std::unique_ptr<Tracker> makeTracker(const std::string &name) {

  if (name == "NullTracker") {
    return std::make_unique<mrs_uav_managers::NullTracker>();
  }

  if (name == "LineTracker") {
    return std::make_unique<mrs_uav_trackers::line_tracker::LineTracker>(
        mrs_uav_trackers::line_tracker::LineTrackerConfig::read(hypha::config("mrs_uav_trackers.line_tracker")));
  }

  throw hypha::ConfigError("trackers: no tracker is named '" + name + "'");
}

/// What the trackers read of the state has to be a number: they divide by nothing, but a NaN would stay in their reference for good.
bool finite(const mrs_msgs::UavState &state) {

  const auto &p = state.pose.position;
  const auto &q = state.pose.orientation;
  const auto &v = state.velocity.linear;

  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) && std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) &&
         std::isfinite(q.w) && std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool finite(const mrs_msgs::Reference &reference) {

  return std::isfinite(reference.position.x) && std::isfinite(reference.position.y) && std::isfinite(reference.position.z) &&
         std::isfinite(reference.heading);
}

bool finite(const mrs_msgs::TrackerCommand &cmd) {

  return std::isfinite(cmd.position.x) && std::isfinite(cmd.position.y) && std::isfinite(cmd.position.z) && std::isfinite(cmd.velocity.x) &&
         std::isfinite(cmd.velocity.y) && std::isfinite(cmd.velocity.z) && std::isfinite(cmd.acceleration.x) && std::isfinite(cmd.acceleration.y) &&
         std::isfinite(cmd.acceleration.z) && std::isfinite(cmd.heading) && std::isfinite(cmd.heading_rate);
}

}  // namespace

TrackerHost::TrackerHost() {

  const hypha::ConfigView settings = hypha::config();

  const std::vector<std::string> names             = settings.required<std::vector<std::string>>("trackers");
  const std::string              null_tracker_name = settings.required<std::string>("null_tracker", hypha::constraints::nonempty());

  for (const std::string &name : names) {

    const bool duplicate = std::ranges::any_of(trackers_, [&name](const Slot &slot) { return slot.name == name; });

    if (duplicate) {
      throw hypha::ConfigError("trackers: '" + name + "' is listed twice");
    }

    trackers_.push_back({name, makeTracker(name)});
  }

  const auto null_tracker = std::ranges::find_if(trackers_, [&null_tracker_name](const Slot &slot) { return slot.name == null_tracker_name; });

  if (null_tracker == trackers_.end()) {
    throw hypha::ConfigError("null_tracker: '" + null_tracker_name + "' is not in trackers");
  }

  null_tracker_idx_ = static_cast<size_t>(null_tracker - trackers_.begin());

  // the end of upstream's initialize(): the null tracker is active
  active_tracker_idx_ = null_tracker_idx_;
  trackers_.at(active_tracker_idx_).tracker->activate(last_tracker_cmd_);
}

void TrackerHost::setup(hypha::Node &) {

  this->setTrigger(uav_state);
}

hypha::State TrackerHost::step(const hypha::CycleTime &time) {

  for (const std_msgs::String &sample : switch_tracker.samples()) {
    answer("switch_tracker", switchTracker(sample.data));
  }

  for (const mrs_msgs::DynamicsConstraints &sample : constraints.samples()) {
    setConstraints(sample);
  }

  for (const mrs_msgs::Reference &sample : goto_reference.samples()) {
    answer("goto", setReference(sample));
  }

  for ([[maybe_unused]] const std_msgs::Empty &sample : hover.samples()) {
    answer("hover", trackers_.at(active_tracker_idx_).tracker->hover());
  }

  if (uav_state.samples().empty()) {
    HYPHA_LOG_WARN_THROTTLE(1.0, "no uav_state, the trackers are not updated and no command is sent");
  }

  for (const mrs_msgs::UavState &sample : uav_state.samples()) {
    control(sample, time);
  }

  publishStatus(time);
  return hypha::companions::stateOf(uav_state, "uav_state");
}

void TrackerHost::answer(const std::string &command, const mrs_uav_managers::Result &result) {

  last_command_ = command;
  last_success_ = result.success;
  last_message_ = result.message;

  if (!result.success) {
    HYPHA_LOG_WARN("{}: {}", command, result.message);
  }
}

mrs_uav_managers::Result TrackerHost::switchTracker(const std::string &tracker_name) {

  if (!got_uav_state_) {
    return {false, "the tracker can not be switched, missing UAV State!"};
  }

  const auto new_tracker = std::ranges::find_if(trackers_, [&tracker_name](const Slot &slot) { return slot.name == tracker_name; });

  if (new_tracker == trackers_.end()) {
    return {false, "the tracker '" + tracker_name + "' does not exist!"};
  }

  const size_t new_tracker_idx = static_cast<size_t>(new_tracker - trackers_.begin());

  if (new_tracker_idx == active_tracker_idx_) {
    return {true, "not switching, the tracker '" + tracker_name + "' is already active!"};
  }

  auto [success, message] = new_tracker->tracker->activate(last_tracker_cmd_);

  if (!success) {
    return {false, "the tracker '" + tracker_name + "' could not be activated: " + message};
  }

  trackers_.at(active_tracker_idx_).tracker->deactivate();

  if (new_tracker_idx == null_tracker_idx_) {
    last_tracker_cmd_ = {};
  }

  active_tracker_idx_ = new_tracker_idx;

  HYPHA_LOG_INFO("tracker switched to '{}'", tracker_name);

  return {true, "the tracker '" + tracker_name + "' was activated"};
}

void TrackerHost::setConstraints(const mrs_msgs::DynamicsConstraints &constraints) {

  // every tracker takes them, also the ones that are not active; the answer is the active tracker's
  for (size_t i = 0; i < trackers_.size(); i++) {

    const Result result = trackers_.at(i).tracker->setConstraints(constraints);

    if (i == active_tracker_idx_) {
      answer("constraints", result);
    }
  }
}

mrs_uav_managers::Result TrackerHost::setReference(const mrs_msgs::Reference &reference) {

  if (!finite(reference)) {
    return {false, "the reference is not valid"};
  }

  return trackers_.at(active_tracker_idx_).tracker->setReference(reference);
}

void TrackerHost::control(const mrs_msgs::UavState &state, const hypha::CycleTime &time) {

  if (!finite(state)) {
    HYPHA_LOG_ERROR_THROTTLE(1.0, "incoming 'uav_state' is not finite!!!");
    return;
  }

  uav_state_     = state;
  got_uav_state_ = true;

  updateTrackers(time);

  if (last_tracker_cmd_) {
    tracker_cmd.send(*last_tracker_cmd_);
  }
}

void TrackerHost::updateTrackers(const hypha::CycleTime &time) {

  std::optional<mrs_msgs::TrackerCommand> tracker_command;

  for (size_t i = 0; i < trackers_.size(); i++) {
    if (i == active_tracker_idx_) {
      tracker_command = trackers_.at(i).tracker->update(uav_state_, mrs_uav_managers::ControlOutput{}, mrs_uav_managers::StepContext{time});
    } else {
      trackers_.at(i).tracker->update(uav_state_, mrs_uav_managers::ControlOutput{}, mrs_uav_managers::StepContext{time});
    }
  }

  if (active_tracker_idx_ == null_tracker_idx_) {
    return;
  }

  if (tracker_command && finite(*tracker_command)) {

    last_tracker_cmd_ = tracker_command;

    if (last_tracker_cmd_->header.frame_id.empty()) {
      last_tracker_cmd_->header.frame_id = uav_state_.header.frame_id;
    }

    if (last_tracker_cmd_->header.stamp.secs == 0 && last_tracker_cmd_->header.stamp.nsecs == 0) {
      last_tracker_cmd_->header.stamp = time.stamp;
    }

    return;
  }

  // upstream hands the UAV to the failsafe or to eland here; the host has neither
  HYPHA_LOG_ERROR_THROTTLE(1.0, "the active tracker gave an invalid command");
  last_tracker_cmd_ = {};
}

void TrackerHost::publishStatus(const hypha::CycleTime &time) {

  tracker_host_msgs::HostStatus message;

  message.header.stamp = time.stamp;
  message.header.frame_id = uav_state_.header.frame_id;

  message.active_tracker = trackers_.at(active_tracker_idx_).name;

  for (const Slot &slot : trackers_) {
    message.trackers.push_back(slot.name);
  }

  message.tracker_status = trackers_.at(active_tracker_idx_).tracker->getStatus();

  message.last_command = last_command_;
  message.last_success = last_success_;
  message.last_message = last_message_;

  status.send(message);
}

}  // namespace tracker_host
