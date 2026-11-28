#include "ur5e_demo/kinematics.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ur5e_demo {

namespace {

KDL::Vector vector(const std::array<double, 3>& v)
{
  return {v[0], v[1], v[2]};
}

constexpr int    kMaxIterations = 300;
constexpr double kDamping = 0.05;

}  // namespace

KDL::Frame toFrame(const Pose& pose)
{
  return {KDL::Rotation::RPY(pose.rpy[0], pose.rpy[1], pose.rpy[2]), vector(pose.position)};
}

Pose toPose(const KDL::Frame& frame)
{
  Pose pose;
  pose.position = {frame.p.x(), frame.p.y(), frame.p.z()};
  frame.M.GetRPY(pose.rpy[0], pose.rpy[1], pose.rpy[2]);
  return pose;
}

Kinematics::Kinematics(const hypha::ConfigView& chain)
{
  namespace constraints = hypha::constraints;
  base_ = chain.required<std::string>("base", constraints::nonempty());
  tip_ = chain.required<std::string>("tip", constraints::nonempty());
  size_t revolute = 0;
  KDL::JntArray lower(kJoints);
  KDL::JntArray upper(kJoints);
  for (const hypha::ConfigView joint : chain.list("joints")) {
    const std::string name = joint.required<std::string>("name", constraints::nonempty());
    const std::string type = joint.required<std::string>("type");
    const std::array<double, 3> rpy = joint.requiredArray<double, 3>("rpy");
    const KDL::Frame            origin(KDL::Rotation::RPY(rpy[0], rpy[1], rpy[2]), vector(joint.requiredArray<double, 3>("xyz")));
    if (type == "fixed") {
      chain_.addSegment(KDL::Segment(name, KDL::Joint(KDL::Joint::Fixed), origin));
    } else if (type == "revolute") {
      if (revolute == kJoints) {
        throw hypha::ConfigError("ur5e_demo: [chain] has more than six revolute joints");
      }
      const std::array<double, 3> axis = joint.requiredArray<double, 3>("axis");
      const double length = std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
      if (!(length > 1e-9)) {
        throw hypha::ConfigError("ur5e_demo: joint '" + name + "' has an axis of no length");
      }
      const double lo = joint.required<double>("lower", constraints::finite());
      const double hi = joint.required<double>("upper", constraints::finite());
      if (!(lo < hi)) {
        throw hypha::ConfigError("ur5e_demo: joint '" + name + "' has an empty range");
      }
      // the joint is placed in its parent by `origin`, then turns: a fixed segment, then a
      // revolute one (KDL turns a segment's joint before its tip frame)
      chain_.addSegment(KDL::Segment(name + "_origin", KDL::Joint(KDL::Joint::Fixed), origin));
      chain_.addSegment(KDL::Segment(
        name,
        KDL::Joint(name, KDL::Vector::Zero(), KDL::Vector(axis[0], axis[1], axis[2]) / length, KDL::Joint::RotAxis),
        KDL::Frame::Identity()));
      names_.push_back(name);
      lower(revolute) = lo;
      upper(revolute) = hi;
      lower_[revolute] = lo;
      upper_[revolute] = hi;
      ++revolute;
    } else {
      throw hypha::ConfigError("ur5e_demo: joint '" + name + "' is of type '" + type + "', not fixed or revolute");
    }
  }
  if (revolute != kJoints) {
    throw hypha::ConfigError(
      "ur5e_demo: [chain] has " + std::to_string(revolute) + " revolute joints, not six");
  }
  fk_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
  // damped least squares: the plain pseudo-inverse of the Jacobian misbehaves near a singularity
  // (a wrist that is straight, an arm that is stretched), and a solution may be close to one
  ikVelocity_ = std::make_unique<KDL::ChainIkSolverVel_wdls>(chain_);
  ikVelocity_->setLambda(kDamping);
  ik_ = std::make_unique<KDL::ChainIkSolverPos_NR_JL>(
    chain_, lower, upper, *fk_, *ikVelocity_, kMaxIterations, 1e-9);
}

KDL::Frame Kinematics::forward(const Joints& q)
{
  KDL::JntArray joints(kJoints);
  for (size_t i = 0; i < kJoints; ++i) {
    joints(i) = q[i];
  }
  KDL::Frame frame;
  fk_->JntToCart(joints, frame);
  return frame;
}

std::optional<Joints> Kinematics::solve(const KDL::Frame& target, const Joints& seed, double tolerance)
{
  KDL::JntArray start(kJoints);
  KDL::JntArray result(kJoints);
  for (size_t i = 0; i < kJoints; ++i) {
    start(i) = std::clamp(seed[i], lower_[i], upper_[i]);
  }
  if (ik_->CartToJnt(start, target, result) < 0) {
    return std::nullopt;
  }
  Joints q{};
  for (size_t i = 0; i < kJoints; ++i) {
    q[i] = result(i);
  }
  // the iteration may stop on its step, not its error: the pose of the answer decides
  const KDL::Twist error = KDL::diff(forward(q), target);
  if (!(error.vel.Norm() <= tolerance && error.rot.Norm() <= tolerance)) {
    return std::nullopt;
  }
  return q;
}

std::optional<Joints> Kinematics::inverse(const KDL::Frame& target, const Joints& seed, double tolerance)
{
  if (const std::optional<Joints> direct = solve(target, seed, tolerance)) {
    return direct;
  }
  // Newton-Raphson converges from near the answer, and a swing of the arm is not near: walk the
  // tool to the target in small steps, each solved from the one before, so that the solution
  // is the one the arm reaches by moving there, on the branch it is on.
  const KDL::Frame start = forward(seed);
  const KDL::Twist delta = KDL::diff(start, target);
  const int steps = std::clamp(static_cast<int>(std::ceil(std::max(delta.vel.Norm() / 0.05, delta.rot.Norm() / 0.2))), 2, 200);
  Joints q = seed;
  for (int i = 1; i <= steps; ++i) {
    const KDL::Frame waypoint = KDL::addDelta(start, delta, static_cast<double>(i) / steps);
    const std::optional<Joints> next = solve(waypoint, q, i == steps ? tolerance : 1e-4);
    if (!next.has_value()) {
      return std::nullopt;
    }
    q = *next;
  }
  return q;
}

}  // namespace ur5e_demo
