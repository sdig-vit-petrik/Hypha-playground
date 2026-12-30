#include "ur5e_demo/ur5e_control.h"

#include <hypha/companions/node_state.h>

#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <chrono>
#include <cmath>

HYPHA_LOG_MODULE_INIT("ur5e_control")

namespace ur5e_demo {

namespace {

namespace constraints = hypha::constraints;

double period()
{
  return static_cast<double>(hypha::config().required<int64_t>("period_ms", constraints::range(1, 1000))) / 1000.0;
}

/// The six positive limits of [limits] @p key.
Joints limit(const char* key)
{
  const Joints values = hypha::config("limits").required<std::array<double, kJoints>>(key);
  for (const double value : values) {
    if (!(value > 0.0) || !std::isfinite(value)) {
      throw hypha::ConfigError(std::string("ur5e_control: [limits] ") + key + " must be six positive numbers");
    }
  }
  return values;
}

std::vector<Waypoint> readWaypoints()
{
  std::vector<Waypoint> waypoints;
  for (const hypha::ConfigView entry : hypha::config().list("waypoints")) {
    waypoints.push_back(Waypoint{
      Pose{entry.required<std::array<double, 3>>("position"), entry.required<std::array<double, 3>>("rpy")},
      entry.required<double>("dwell_s", constraints::range(0.0, 3600.0))});
  }
  return waypoints;
}

/// A lock with a `silence_ms` expires: silent, it is locked (the rule of twist_mux).
bool safetyLockExpires()
{
  return hypha::config("ports.inputs.safety_lock").optional<int64_t>("silence_ms").has_value();
}

/// The bound of a /tool_path message: the trail's poses, each with the frame of its header.
uint64_t trailBound()
{
  const uint64_t points = static_cast<uint64_t>(hypha::config().optional<int64_t>("trail_points", 600, constraints::range(0, 100000)));
  return 4096 + points * 160;
}

geometry_msgs::PoseStamped poseMessage(const Pose& pose, const std::string& frame, const hypha_msgs::RosTime& stamp)
{
  geometry_msgs::PoseStamped message;
  message.header.stamp = stamp;
  message.header.frame_id = frame;
  message.pose.position.x = pose.position[0];
  message.pose.position.y = pose.position[1];
  message.pose.position.z = pose.position[2];
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double w = 1.0;
  toFrame(pose).M.GetQuaternion(x, y, z, w);
  message.pose.orientation.x = x;
  message.pose.orientation.y = y;
  message.pose.orientation.z = z;
  message.pose.orientation.w = w;
  return message;
}

}  // namespace

Ur5eControl::Ur5eControl()
  : safety_lock(*this, "safety_lock", optionalTopic, hypha::unsupervised(!safetyLockExpires())),
    tool_path(*this, "tool_path", hypha::maxPayloadDynamic(trailBound())),
    // each status is named `<node>: <task>`; a harness has no node to ask
    diagnostic_updater_(diagnostics, hypha::config("node").optional<std::string>("name", std::string("ur5e_control"))),
    kinematics_(),
    waypoints_(readWaypoints()),
    frame_id_(hypha::config().required<std::string>("frame_id", constraints::nonempty())),
    period_s_(period()),
    loop_(hypha::config().required<bool>("loop")),
    goal_hold_(hypha::Duration::fromSeconds(hypha::config().required<double>("goal_hold_s", constraints::range(0.0, 3600.0)))),
    trajectory_(period_s_),
    trail_points_(static_cast<size_t>(hypha::config().optional<int64_t>("trail_points", 600, constraints::range(0, 100000)))),
    trail_period_(hypha::Duration::fromSeconds(hypha::config().optional<double>("trail_period_s", 0.05, constraints::range(0.001, 60.0)))),
    trail_publish_(hypha::Duration::fromSeconds(hypha::config().optional<double>("trail_publish_s", 0.1, constraints::range(0.01, 60.0)))),
    tracking_warn_rad_(hypha::config().optional<double>("tracking_warn_rad", 0.4, constraints::positive())),
    safety_lock_expires_(safetyLockExpires())
{
  home_ = hypha::config().required<std::array<double, kJoints>>("home");
  demo_mode_ = hypha::config().optional<bool>("demo_mode", true);
  path_.header.frame_id = frame_id_;
  diagnostic_updater_.setHardwareID("None");
  diagnostic_updater_.add("Tracking", this, &Ur5eControl::trackingDiagnostics);
  // the trajectory goes from where the arm is to where the inverse kinematics says, in time, with
  // every joint arriving together
  input_.max_velocity = limit("velocity");
  input_.max_acceleration = limit("acceleration");
  input_.max_jerk = limit("jerk");
  this->setTrigger(joint_states);
}

bool Ur5eControl::readState(const sensor_msgs::JointState& state)
{
  const std::vector<std::string>& names = kinematics_.jointNames();
  Joints measured{};
  for (size_t i = 0; i < kJoints; ++i) {
    const auto at = std::find(state.name.begin(), state.name.end(), names[i]);
    const size_t index = static_cast<size_t>(at - state.name.begin());
    if (at == state.name.end() || index >= state.position.size() || !std::isfinite(state.position[index])) {
      HYPHA_LOG_WARN_THROTTLE(5.0, "a JointState with no finite position for '{}' is ignored", names[i]);
      return false;
    }
    measured[i] = state.position[index];
  }
  measured_ = measured;
  return true;
}

bool Ur5eControl::moveTo(const Pose& pose, const hypha::CycleTime&)
{
  // the solution nearest where the trajectory is: a motion stays on one branch of the arm
  const std::optional<Joints> q = kinematics_.inverse(toFrame(pose), input_.current_position);
  if (!q.has_value()) {
    return false;
  }
  input_.target_position = *q;
  input_.target_velocity = {};
  input_.target_acceleration = {};
  target_ = pose;
  target_changed_ = true;
  phase_ = Phase::Moving;
  return true;
}

void Ur5eControl::visitNext(const hypha::CycleTime& time)
{
  const size_t count = waypoints_.size();
  if (count == 0) {
    return;
  }
  const size_t first = waypoint_.has_value() ? *waypoint_ + 1 : 0;
  for (size_t attempt = 0; attempt < count; ++attempt) {
    const size_t index = first + attempt;
    if (!loop_ && index >= count) {
      return;  // the program is over: the arm stands
    }
    const size_t waypoint = index % count;
    if (moveTo(waypoints_[waypoint].pose, time)) {
      waypoint_ = waypoint;
      dwell_ = hypha::Duration::fromSeconds(waypoints_[waypoint].dwell_s);
      to_waypoint_ = true;
      return;
    }
    HYPHA_LOG_WARN("waypoint {} cannot be reached from where the arm is: skipped", waypoint);
  }
  // none can be reached from here: try again later
  dwell_until_ = time.now + hypha::Duration::fromSeconds(1.0);
}

hypha::State Ur5eControl::step(const hypha::CycleTime& time)
{
  const auto began = std::chrono::steady_clock::now();

  // a fallback step has no state: the trajectory runs on the arm's steps only
  const bool haveState = !joint_states.samples().empty() && readState(joint_states.samples().back());

  if (haveState && phase_ == Phase::WaitingForState) {
    // the trajectory starts at rest where the arm is
    input_.current_position = measured_;
    input_.current_velocity = {};
    input_.current_acceleration = {};
    input_.target_position = measured_;
    command_ = measured_;
    phase_ = Phase::Dwelling;
    dwell_until_ = time.now;
  } else if (haveState) {
    // how far the arm is from what it was commanded last step: the lag of its servos
    for (size_t i = 0; i < kJoints; ++i) {
      tracking_error_ = std::max(tracking_error_, std::abs(command_[i] - measured_[i]));
    }
  }

  serve(time, haveState);

  // the lock of the watchdog: a halt like a pause's, which ends with the lock
  locked_ = safety_lock.enabled()
            && ((safety_lock_expires_ && !safety_lock.usable()) || (safety_lock.usable() && safety_lock->data));
  if (was_halted_ && !halted()) {
    resume();
  }
  was_halted_ = halted();

  if (haveState) {
    if (time.dt.has_value() && std::abs(time.dt->nanos() * 1e-9 - period_s_) > 0.1 * period_s_) {
      HYPHA_LOG_WARN_THROTTLE(5.0, "the step is {} s, the trajectory is planned for {} s (period_ms)", time.dt->nanos() * 1e-9, period_s_);
    }

    if (goal.enabled() && goal.fresh() && goal.usable()) {
      const std::string refused = goTo(*goal, time);
      if (!refused.empty()) {
        HYPHA_LOG_WARN("a goal is ignored: {}", refused);
      }
    }

    if (!halted() && demo_mode_ && phase_ == Phase::Dwelling && time.now >= dwell_until_) {
      visitNext(time);
    }

    if (phase_ == Phase::Moving) {
      // a halt brakes to rest within the limits, wherever that is; it does not hold the arm at the target
      input_.control_interface = halted() ? ruckig::ControlInterface::Velocity : ruckig::ControlInterface::Position;
      if (halted()) {
        input_.target_velocity = {};
      }
      const ruckig::Result result = trajectory_.update(input_, output_);
      if (result < 0) {
        HYPHA_LOG_ERROR("the trajectory is refused (ruckig result {}): the arm holds", static_cast<int>(result));
        input_.current_velocity = {};
        input_.current_acceleration = {};
        input_.target_position = input_.current_position;
        phase_ = Phase::Dwelling;
        dwell_until_ = time.now + hypha::Duration::fromSeconds(1.0);
      } else {
        command_ = output_.new_position;
        command_velocity_ = output_.new_velocity;
        output_.pass_to_input(input_);
        if (result == ruckig::Result::Finished) {
          if (halted()) {
            // at rest, short of the target: the end of the halt goes on to it
            resume_pending_ = true;
            phase_ = Phase::Dwelling;
            dwell_until_ = time.now;
          } else {
            if (to_waypoint_) {
              ++visits_;
            }
            phase_ = Phase::Dwelling;
            dwell_until_ = time.now + dwell_;
          }
        }
      }
    }
    if (phase_ == Phase::Dwelling) {
      command_velocity_ = {};
    }

    trail(time);
    send(time);
  }

  const double micros = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - began).count();
  step_max_us_ = std::max(step_max_us_, micros);
  step_total_us_ += micros;
  ++steps_;
  diagnostic_updater_.update(time.now);
  return hypha::companions::stateOf(joint_states, "joint state");
}

std::string Ur5eControl::goTo(const geometry_msgs::PoseStamped& message, const hypha::CycleTime& time)
{
  const geometry_msgs::Pose& p = message.pose;
  if (!message.header.frame_id.empty() && message.header.frame_id != frame_id_) {
    return "the pose is in frame '" + message.header.frame_id + "', the arm's base is '" + frame_id_ + "'";
  }
  const KDL::Rotation rotation = KDL::Rotation::Quaternion(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w);
  const Pose          pose = toPose(KDL::Frame(rotation, KDL::Vector(p.position.x, p.position.y, p.position.z)));
  if (!moveTo(pose, time)) {
    return "the pose (" + std::to_string(p.position.x) + ", " + std::to_string(p.position.y) + ", " + std::to_string(p.position.z)
           + ") cannot be reached";
  }
  dwell_ = goal_hold_;
  to_waypoint_ = false;
  resume_pending_ = false;
  return {};
}

void Ur5eControl::goHome(const hypha::CycleTime&)
{
  input_.target_position = home_;
  input_.target_velocity = {};
  input_.target_acceleration = {};
  target_ = toPose(kinematics_.forward(home_));
  target_changed_ = true;
  phase_ = Phase::Moving;
  dwell_ = goal_hold_;
  to_waypoint_ = false;
  resume_pending_ = false;
}

void Ur5eControl::resume()
{
  input_.control_interface = ruckig::ControlInterface::Position;
  input_.target_velocity = {};
  if (resume_pending_) {
    resume_pending_ = false;
    phase_ = Phase::Moving;
  }
}

void Ur5eControl::serve(const hypha::CycleTime& time, bool haveState)
{
  for (auto& request : home.requests()) {
    std_srvs::Trigger::Response response;
    response.success = haveState;
    response.message = haveState ? "going home" : "no joint state yet";
    if (haveState) {
      goHome(time);
    }
    request.reply(response);
  }
  for (auto& request : pause.requests()) {
    paused_ = (*request).data;
    std_srvs::SetBool::Response response;
    response.success = true;
    response.message = paused_ ? "paused" : (locked_ ? "resumed, but the safety lock still halts the arm" : "resumed");
    request.reply(response);
  }
  for (auto& request : demo_mode.requests()) {
    demo_mode_ = (*request).data;
    if (demo_mode_ && phase_ == Phase::Dwelling) {
      dwell_until_ = time.now;  // the program goes on at once, not after a dwell that nobody is waiting for
    }
    std_srvs::SetBool::Response response;
    response.success = true;
    response.message = demo_mode_ ? "the waypoints go on" : "the arm stands at the end of each motion";
    request.reply(response);
  }
  for (auto& request : set_target.requests()) {
    ur5e_demo_msgs::SetTarget::Response response;
    const std::string refused = haveState ? goTo((*request).target, time) : std::string("no joint state yet");
    response.success = refused.empty();
    response.message = refused.empty() ? "going there" : refused;
    request.reply(response);
  }
}

void Ur5eControl::trail(const hypha::CycleTime& time)
{
  if (trail_points_ == 0) {
    return;
  }
  if (time.now >= trail_next_) {
    path_.poses.push_back(poseMessage(toPose(kinematics_.forward(measured_)), frame_id_, time.stamp));
    if (path_.poses.size() > trail_points_) {
      path_.poses.erase(path_.poses.begin());
    }
    trail_next_ = time.now + trail_period_;
    trail_dirty_ = true;
  }
  if (trail_publish_.poll(time) && trail_dirty_) {
    path_.header.stamp = time.stamp;
    tool_path.send(path_);
    trail_dirty_ = false;
  }
}

void Ur5eControl::trackingDiagnostics(hypha::DiagnosticStatusWrapper& status)
{
  const char* phase = phase_ == Phase::WaitingForState ? "waiting for the arm" : phase_ == Phase::Moving ? "moving" : "standing";
  // the cycle's own counters since the last report; a harness runs no cycle and has none
  const hypha::CycleHealth health = this->health().value_or(reported_health_);
  const uint64_t missed = health.missed_periods - reported_health_.missed_periods;
  const uint64_t failed_sends = health.output_failures - reported_health_.output_failures;
  reported_health_ = health;
  status.add("tracking_error_rad", tracking_error_);
  status.add("tracking_warn_rad", tracking_warn_rad_);
  status.add("step_mean_us", steps_ == 0 ? 0.0 : step_total_us_ / static_cast<double>(steps_));
  status.add("step_max_us", step_max_us_);
  status.add("missed_steps", static_cast<double>(missed));
  status.add("failed_sends", static_cast<double>(failed_sends));
  status.add("phase", std::string(phase));
  status.add("paused", std::string(paused_ ? "yes" : "no"));
  status.add("locked", std::string(locked_ ? "yes" : "no"));
  status.add("demo_mode", std::string(demo_mode_ ? "yes" : "no"));
  status.add("visits", static_cast<double>(visits_));

  if (phase_ == Phase::WaitingForState) {
    status.summary(diagnostic_msgs::DiagnosticStatus::WARN, "No joint state yet");
  } else if (missed > 0) {
    status.summary(diagnostic_msgs::DiagnosticStatus::WARN, "Steps were missed");
  } else if (failed_sends > 0) {
    status.summary(diagnostic_msgs::DiagnosticStatus::WARN, "Sends failed");
  } else if (locked_) {
    status.summary(diagnostic_msgs::DiagnosticStatus::WARN, "Halted by the safety lock");
  } else if (tracking_error_ > tracking_warn_rad_) {
    status.summary(diagnostic_msgs::DiagnosticStatus::WARN, "The arm lags its command");
  } else {
    status.summary(diagnostic_msgs::DiagnosticStatus::OK, "Tracking");
  }
  // the next report is of the next second
  tracking_error_ = 0.0;
  step_max_us_ = 0.0;
  step_total_us_ = 0.0;
  steps_ = 0;
}

void Ur5eControl::send(const hypha::CycleTime& time)
{
  sensor_msgs::JointState message;
  message.header.stamp = time.stamp;
  message.name = kinematics_.jointNames();
  message.position.assign(command_.begin(), command_.end());
  message.velocity.assign(command_velocity_.begin(), command_velocity_.end());
  joint_command.send(message);
  if (target_changed_) {
    target_changed_ = false;
    target_pose.send(poseMessage(target_, frame_id_, time.stamp));
  }
}

}  // namespace ur5e_demo
