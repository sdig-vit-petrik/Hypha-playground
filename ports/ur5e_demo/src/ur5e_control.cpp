#include "ur5e_demo/ur5e_control.h"

#include <hypha_log/hypha_log.h>

#include <algorithm>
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
  const Joints values = hypha::config("limits").requiredArray<double, kJoints>(key);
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
      Pose{entry.requiredArray<double, 3>("position"), entry.requiredArray<double, 3>("rpy")},
      entry.required<double>("dwell_s", constraints::range(0.0, 3600.0))});
  }
  return waypoints;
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
  : kinematics_(),
    waypoints_(readWaypoints()),
    frame_id_(hypha::config().required<std::string>("frame_id", constraints::nonempty())),
    period_s_(period()),
    loop_(hypha::config().required<bool>("loop")),
    goal_hold_(hypha::Duration::fromSeconds(hypha::config().required<double>("goal_hold_s", constraints::range(0.0, 3600.0)))),
    trajectory_(period_s_)
{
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

void Ur5eControl::step(const hypha::CycleTime& time)
{
  // a fallback step has no state: the trajectory runs on the arm's steps only
  if (joint_states.samples().empty() || !readState(joint_states.samples().back())) {
    return;
  }
  if (time.dt.has_value() && std::abs(time.dt->nanos() * 1e-9 - period_s_) > 0.1 * period_s_) {
    HYPHA_LOG_WARN_THROTTLE(5.0, "the step is {} s, the trajectory is planned for {} s (period_ms)", time.dt->nanos() * 1e-9, period_s_);
  }

  if (phase_ == Phase::WaitingForState) {
    // the trajectory starts at rest where the arm is
    input_.current_position = measured_;
    input_.current_velocity = {};
    input_.current_acceleration = {};
    input_.target_position = measured_;
    command_ = measured_;
    phase_ = Phase::Dwelling;
    dwell_until_ = time.now;
  }

  if (goal.enabled() && goal.fresh() && goal.usable()) {
    const geometry_msgs::PoseStamped& message = *goal;
    const geometry_msgs::Pose&        p = message.pose;
    if (!message.header.frame_id.empty() && message.header.frame_id != frame_id_) {
      HYPHA_LOG_WARN("a goal in frame '{}' is ignored: the arm's base is '{}'", message.header.frame_id, frame_id_);
    } else {
      const KDL::Rotation rotation = KDL::Rotation::Quaternion(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w);
      Pose pose = toPose(KDL::Frame(rotation, KDL::Vector(p.position.x, p.position.y, p.position.z)));
      if (moveTo(pose, time)) {
        dwell_ = goal_hold_;
        to_waypoint_ = false;
      } else {
        HYPHA_LOG_WARN("the goal ({:.3f}, {:.3f}, {:.3f}) cannot be reached: ignored", p.position.x, p.position.y, p.position.z);
      }
    }
  }

  if (phase_ == Phase::Dwelling && time.now >= dwell_until_) {
    visitNext(time);
  }

  if (phase_ == Phase::Moving) {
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
        if (to_waypoint_) {
          ++visits_;
        }
        phase_ = Phase::Dwelling;
        dwell_until_ = time.now + dwell_;
      }
    }
  }
  if (phase_ == Phase::Dwelling) {
    command_velocity_ = {};
  }

  send(time);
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
