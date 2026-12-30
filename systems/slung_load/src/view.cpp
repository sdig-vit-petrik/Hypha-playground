#include "slung_load/view.h"

#include "slung_load/plan.h"

#include <hypha_log/hypha_log.h>

#include <cmath>
#include <fstream>
#include <sstream>

namespace slung_load {

namespace {

constexpr const char* kWorld = "world";
constexpr double      kPlanSpacing = 0.05;  // s, between two poses of /load/plan: the knots of a plan

std::string contentsOf(const std::string& path)
{
  std::ifstream in(path);
  if (!in) {
    throw hypha::ConfigError("slung_load_view: cannot open " + path);
  }
  std::ostringstream text;
  text << in.rdbuf();
  return text.str();
}

/// False for what no frame can be made of: nothing was filled in, or it is not a number.
bool usableLength(double squared)
{
  return std::isfinite(squared) && squared > 1e-12;
}

Vec3 vector(const geometry_msgs::Vector3& v)
{
  return {v.x, v.y, v.z};
}

Vec3 vector(const geometry_msgs::Point& p)
{
  return {p.x, p.y, p.z};
}

Eigen::Quaterniond quaternion(const geometry_msgs::Quaternion& q)
{
  return {q.w, q.x, q.y, q.z};
}

void addFrame(tf2_msgs::TFMessage& out, const hypha_msgs::RosTime& stamp, const std::string& child, const Vec3& position,
  const Eigen::Quaterniond& attitude)
{
  if (!position.allFinite() || !usableLength(attitude.squaredNorm())) {
    return;
  }
  const Eigen::Quaterniond q = attitude.normalized();
  geometry_msgs::TransformStamped t;
  t.header.stamp = stamp;
  t.header.frame_id = kWorld;
  t.child_frame_id = child;
  t.transform.translation.x = position.x();
  t.transform.translation.y = position.y();
  t.transform.translation.z = position.z();
  t.transform.rotation.w = q.w();
  t.transform.rotation.x = q.x();
  t.transform.rotation.y = q.y();
  t.transform.rotation.z = q.z();
  out.transforms.push_back(std::move(t));
}

}  // namespace

SlungLoadView::SlungLoadView()
{
  namespace constraints = hypha::constraints;
  const auto& config = hypha::config();
  uav_hook_ = Vehicle::load(config.path("vehicle_file")).uav_hook;
  description_.data = contentsOf(config.path("urdf_file"));

  const double length = config.required<double>("trail_s", constraints::positive());
  const double rate = config.required<double>("trail_rate_hz", constraints::positive());
  trail_length_ = static_cast<int64_t>(length * 1e9);
  trail_period_ = static_cast<int64_t>(1e9 / rate);
  trail_points_ = static_cast<size_t>(std::ceil(length * kRate)) + 1;

  const Plan plan = Plan::load(config.path("plan_file"));
  plan_path_.header.frame_id = kWorld;
  const auto steps = static_cast<size_t>(std::ceil(plan.duration() / kPlanSpacing - 1e-6));
  for (size_t k = 0; k <= steps; ++k) {
    const State x = plan.state(static_cast<double>(k) * kPlanSpacing);
    geometry_msgs::PoseStamped pose;
    pose.header.frame_id = kWorld;
    pose.pose.position.x = x[at::position];
    pose.pose.position.y = x[at::position + 1];
    pose.pose.position.z = x[at::position + 2];
    pose.pose.orientation.w = x[at::attitude];
    pose.pose.orientation.x = x[at::attitude + 1];
    pose.pose.orientation.y = x[at::attitude + 2];
    pose.pose.orientation.z = x[at::attitude + 3];
    plan_path_.poses.push_back(std::move(pose));
  }

  this->setRate(hypha::Hz(kRate));
}

hypha::State SlungLoadView::step(const hypha::CycleTime& time)
{
  if (!sent_once_) {
    plan_path_.header.stamp = time.stamp;
    robot_description.send(description_);
    this->plan.send(plan_path_);
    sent_once_ = true;
    HYPHA_LOG_INFO("Sent the model ({} bytes) and the plan ({} poses)", description_.data.size(), plan_path_.poses.size());
  }
  this->sendTransforms(time);
  this->sendTrail(time);
  return hypha::ready();
}

void SlungLoadView::sendTransforms(const hypha::CycleTime& time)
{
  tf2_msgs::TFMessage out;
  if (formation.has()) {
    const auto& load = formation.lastKnown().pose;
    addFrame(out, time.stamp, "load", vector(load.position), quaternion(load.orientation));
  }
  const std::array<const Latest<nav_msgs::Odometry>*, kUavs> uavs{&uav1, &uav2, &uav3, &uav4};
  for (int i = 0; i < kUavs; ++i) {
    if (!uavs[i]->has()) {
      continue;
    }
    const auto&              pose = uavs[i]->lastKnown().pose.pose;
    const Vec3               position = vector(pose.position);
    const Eigen::Quaterniond attitude = quaternion(pose.orientation);
    const std::string        number = std::to_string(i + 1);
    addFrame(out, time.stamp, "uav" + number, position, attitude);
    if (!formation.has() || !usableLength(attitude.squaredNorm())) {
      continue;
    }
    const Vec3 direction = vector(formation.lastKnown().cable_direction[i]);
    if (usableLength(direction.squaredNorm())) {
      addFrame(out, time.stamp, "cable" + number, position + attitude.normalized() * uav_hook_,
        Eigen::Quaterniond::FromTwoVectors(Vec3::UnitZ(), direction));
    }
  }
  if (!out.transforms.empty()) {
    tf.send(out);
  }
}

void SlungLoadView::sendTrail(const hypha::CycleTime& time)
{
  const int64_t now = time.now.nanos();
  if (formation.has() && formation.fresh()) {
    const auto& position = formation.lastKnown().pose.position;
    if (vector(position).allFinite()) {
      geometry_msgs::PoseStamped pose;
      pose.header.stamp = time.stamp;
      pose.header.frame_id = kWorld;
      pose.pose.position = position;
      pose.pose.orientation.w = 1.0;
      poses_.push_back(std::move(pose));
      const auto age = [now](const geometry_msgs::PoseStamped& p) {
        return now - hypha::fromRosTime(p.header.stamp)->nanos();
      };
      while (poses_.size() > trail_points_ || age(poses_.front()) > trail_length_) {
        poses_.pop_front();
      }
      trail_changed_ = true;
    }
  }
  // a millisecond early counts: the steps of 33.3 ms are not a whole part of a period to the nanosecond
  if (!trail_changed_ || now + 1'000'000 < next_trail_) {
    return;
  }
  next_trail_ = next_trail_ + trail_period_ > now ? next_trail_ + trail_period_ : now + trail_period_;
  nav_msgs::Path path;
  path.header.stamp = time.stamp;
  path.header.frame_id = kWorld;
  path.poses.assign(poses_.begin(), poses_.end());
  trail.send(path);
  trail_changed_ = false;
}

}  // namespace slung_load
