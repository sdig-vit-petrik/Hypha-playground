#include "nav2d/mission.h"

#include <hypha_log/hypha_log.h>

#include <cmath>

HYPHA_LOG_MODULE_INIT("nav2d_mission")

namespace nav2d {

namespace constraints = hypha::constraints;

Mission::Mission()
{
  const hypha::ConfigView p = hypha::config();
  const std::vector<double> xs = p.requiredArray<double>("goal_x");
  const std::vector<double> ys = p.requiredArray<double>("goal_y");
  const std::vector<double> yaws = p.requiredArray<double>("goal_yaw");
  if (xs.empty() || xs.size() != ys.size() || xs.size() != yaws.size()) {
    throw hypha::ConfigError("nav2d_mission: goal_x, goal_y and goal_yaw must have one value for each goal, and one goal at least");
  }
  for (size_t i = 0; i < xs.size(); ++i) {
    goals_.push_back({xs[i], ys[i], yaws[i]});
  }
  start_delay_s_ = p.optional<double>("start_delay_s", 5.0, constraints::range(0.0, 3600.0));
  resend_s_ = p.optional<double>("resend_s", 3.0, constraints::range(0.1, 3600.0));
  timeout_s_ = p.optional<double>("timeout_s", 300.0, constraints::range(1.0, 86400.0));
  loop_ = p.optional<bool>("loop", false);
  this->setRate(hypha::Hz(p.optional<double>("rate_hz", 10.0, constraints::range(0.1, 1000.0))));
}

geometry_msgs::PoseStamped Mission::message(const Goal& g, const hypha::CycleTime& time) const
{
  geometry_msgs::PoseStamped pose;
  pose.header.frame_id = "map";
  pose.header.stamp = time.stamp;
  pose.pose.position.x = g.x;
  pose.pose.position.y = g.y;
  pose.pose.orientation.z = std::sin(g.yaw / 2.0);
  pose.pose.orientation.w = std::cos(g.yaw / 2.0);
  return pose;
}

bool Mission::isCurrent(const move_base_msgs::MoveBaseStatus& s) const
{
  const Goal& g = goals_[reached_];
  return std::hypot(s.goal.pose.position.x - g.x, s.goal.pose.position.y - g.y) < 1e-6;
}

void Mission::step(const hypha::CycleTime& time)
{
  if (!started_) {
    started_ = time.now;
    std_msgs::Bool no;
    done.send(no);
    failed.send(no);
  }
  if (done_ || failed_) {
    return;
  }
  const double elapsed = static_cast<double>((time.now - *started_).nanos()) * 1e-9;

  for (const move_base_msgs::MoveBaseStatus& s : status.samples()) {
    if (reached_ >= goals_.size() || !isCurrent(s)) {
      continue;
    }
    if (s.state == move_base_msgs::MoveBaseStatus::ACTIVE) {
      active_seen_ = true;
    } else if (s.state == move_base_msgs::MoveBaseStatus::SUCCEEDED && active_seen_) {
      HYPHA_LOG_INFO("Goal {} of {} reached", reached_ + 1, goals_.size());
      ++reached_;
      active_seen_ = false;
      last_sent_.reset();
    } else if (s.state == move_base_msgs::MoveBaseStatus::ABORTED || s.state == move_base_msgs::MoveBaseStatus::PREEMPTED) {
      HYPHA_LOG_ERROR("Goal {} ended {}: {}", reached_ + 1, s.state == move_base_msgs::MoveBaseStatus::ABORTED ? "ABORTED" : "PREEMPTED", s.text);
      failed_ = true;
    }
  }

  if (reached_ == goals_.size() && loop_) {
    HYPHA_LOG_INFO("Lap {} complete: {} goals in {:.1f} s; again", laps_ + 1, goals_.size(), elapsed);
    ++laps_;
    reached_ = 0;
    active_seen_ = false;
    last_sent_.reset();
    started_ = time.now;
    return;
  }
  if (reached_ == goals_.size()) {
    HYPHA_LOG_INFO("Mission complete: {} goals in {:.1f} s", goals_.size(), elapsed);
    done_ = true;
  } else if (elapsed > timeout_s_) {
    HYPHA_LOG_ERROR("Mission not complete in {:.0f} s: {} of {} goals", timeout_s_, reached_, goals_.size());
    failed_ = true;
  } else if (elapsed >= start_delay_s_ && !active_seen_) {
    const bool due = !last_sent_ || static_cast<double>((time.now - *last_sent_).nanos()) * 1e-9 >= resend_s_;
    if (due) {
      last_sent_ = time.now;
      HYPHA_LOG_INFO("Sending goal {} of {}: ({:.2f}, {:.2f})", reached_ + 1, goals_.size(), goals_[reached_].x, goals_[reached_].y);
      goal.send(message(goals_[reached_], time));
    }
  }

  if (done_ || failed_) {
    std_msgs::Bool yes;
    yes.data = true;
    (done_ ? done : failed).send(yes);
  }
}

}  // namespace nav2d
