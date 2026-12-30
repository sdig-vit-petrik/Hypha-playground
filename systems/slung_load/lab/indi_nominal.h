#pragma once

/// @file
/// Nominal: what the load, the cables and the aircraft would do if nothing went wrong, for the load and the wind that there really are.
///
/// The system is flat: from the way of the load and how its cables share the pull, all else follows. The plan is that for the load of
/// the file in still air. A heavier load pulls harder in the same directions; the wind on it is held by all four cables alike,
/// which turns them. Where the hooks then have to be is known at once, and nobody has to find it out by an error.

#include "indi_uav.h"
#include "slung_load/formation_mpc.h"
#include "slung_load/plan.h"
#include "slung_load/trajectory.h"

namespace slung_load::lab {

struct Course
{
  Vec3                  position, velocity, acceleration;  ///< of the load
  Eigen::Quaterniond    turn;
  Vec3                  rate, spin_up;  ///< of the load, body
  std::array<Motion, 4> uavs;
};

class Nominal
{
public:
  struct Knot
  {
    Eigen::Quaterniond turn;
    Vec3               rate;
  };

  /// @param stiffness of the cables, as it is taken for: how far below its aircraft a pull has the load
  Nominal(const Vehicle& vehicle, const Plan& plan, double start, double stiffness) : v_(vehicle), stiffness_(stiffness), bodies_(4, WholeBody(vehicle))
  {
    way_ = {start, FormationMpc::kStep, {}};
    for (int i = 0; i < 4; ++i) {
      bodies_[i].follow(ownPath(v_, plan, start, i));
    }
    const long steps = std::max(1L, std::lround(plan.duration() / way_.step));
    for (long k = 0; k <= steps; ++k) {
      const State x = plan.state(static_cast<double>(k) * way_.step), dx = FormationMpc::derivative(x, Input::Zero(), v_.still());
      way_.knots.push_back({part(x, at::position), part(x, at::velocity), part(dx, at::velocity), part(dx, at::body_rate)});
      Knot knot{attitude(x).normalized(), part(x, at::body_rate)};
      if (!knots_.empty() && knot.turn.dot(knots_.back().turn) < 0) {
        knot.turn.coeffs() *= -1;
      }
      knots_.push_back(knot);
    }
  }

  double start() const { return way_.start; }
  double step() const { return way_.step; }
  size_t size() const { return knots_.size(); }

  Course at(double time, const Outside& outside) const
  {
    Course c;
    const auto way = way_.at(time);
    c.position = way.position, c.velocity = way.velocity, c.acceleration = way.acceleration, c.spin_up = way.pull;
    const double place = std::clamp((time - way_.start) / way_.step, 0.0, static_cast<double>(knots_.size() - 1) - 1e-9);
    const auto   k = static_cast<size_t>(place);
    const double share = place - static_cast<double>(k);
    c.turn = knots_[k].turn.slerp(share, knots_[k + 1].turn);
    c.rate = (1 - share) * knots_[k].rate + share * knots_[k + 1].rate;

    std::array<std::array<Moment, 4>, 3> around;
    for (int n = 0; n < 3; ++n) {
      around[n] = this->moments(time + (n - 1) * kAside, outside);
    }
    for (int i = 0; i < 4; ++i) {
      const Moment &a = around[0][i], &b = around[1][i], &d = around[2][i];
      const Vec3    bend = (a.shift - 2 * b.shift + d.shift) / (kAside * kAside);
      const auto    up = [&](const Moment& m) {
        const Vec3 force = v_.uav_mass * (m.plan.acceleration + bend + Vec3(0, 0, v_.gravity)) - m.pull;
        return Vec3(force / std::max(force.norm(), 1.0));
      };
      const Vec3 u0 = up(a), u1 = up(b), u2 = up(d);
      Motion&    m = c.uavs[i];
      m = b.plan;
      m.centre += b.shift, m.velocity += (d.shift - a.shift) / (2 * kAside), m.acceleration += bend;
      m.pull = b.pull;
      m.thrust = (v_.uav_mass * (m.acceleration + Vec3(0, 0, v_.gravity)) - m.pull).norm();
      m.up = u1, m.rate = u1.cross((u2 - u0) / (2 * kAside)), m.spin_up = u1.cross((u2 - 2 * u1 + u0) / (kAside * kAside));
    }
    return c;
  }

private:
  static constexpr double kAside = 0.025;  // s, over which the shifts are differentiated: the pulls of a plan have a kink every 0.05 s
  static constexpr double kLeast = 2.0;    // N, of a pull that has a direction

  struct Moment
  {
    Motion plan;
    Vec3   shift, pull;
  };

  std::array<Moment, 4> moments(double time, const Outside& outside) const
  {
    std::array<Moment, 4> result;
    const Vec3   velocity = way_.at(time).velocity;
    const double heavier = outside.load_mass / v_.load_mass;
    const Vec3   more = (v_.drag(v_.load_area, velocity, outside.wind) - heavier * v_.drag(v_.load_area, velocity, Vec3::Zero())) / 4;
    for (int i = 0; i < 4; ++i) {
      Moment& m = result[i];
      m.plan = bodies_[i].at(time);
      const Vec3 s = m.plan.pull.normalized();
      m.pull = heavier * m.plan.pull + more;
      if (const double size = m.pull.norm(); size < kLeast) {
        m.pull *= kLeast / std::max(size, 0.1);
      }
      m.shift = m.plan.pull / v_.cable_stiffness - m.pull / stiffness_ - v_.cable_length * (m.pull.normalized() - s);
    }
    return result;
  }

  Vehicle                v_;
  double                 stiffness_;
  std::vector<WholeBody> bodies_;
  HookTrajectory         way_;  ///< of the load; as pull its angular acceleration
  std::vector<Knot>      knots_;
};

}  // namespace slung_load::lab
