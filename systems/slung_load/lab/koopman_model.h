#pragma once

/// @file
/// The formation for the Koopman law: load, aircraft with the direction of their thrust, rotors that lag, and cables as springs that only pull.
/// All in the world frame, where translation is linear in the forces. The nose of an aircraft is left out: it does not matter to the load.

#include "../inc/slung_load/error_state.h"
#include "slung_load/formation_mpc.h"
#include "slung_load/plan.h"
#include "slung_load/trajectory.h"

#include <algorithm>
#include <array>
#include <fstream>
#include <string>
#include <vector>

namespace slung_load::lab::koopman {

inline constexpr int kLoad = 12, kEach = 16, kX = kLoad + 4 * kEach, kU = 16;
/// Where a part of the error is. Load: p v turn rate; aircraft: p v turn rate torque thrust.
constexpr int of(int i, int part = 0) { return kLoad + kEach * i + part; }

/// What a flight has that no file knows; constant or slow.
struct Unknown
{
  Vec3                  wind{Vec3::Zero()}, push{Vec3::Zero()};  ///< push: N on the load
  double                mass{2.0};
  std::array<double, 4> factor{1, 1, 1, 1}, longer{};            ///< strength of the rotors; m that a cable is longer
  double                flap{0}, inflow{0};                     ///< N s/m: what the rotors of an aircraft lose sideways and along their axis
  std::array<Vec3, 4>   other{Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};  ///< N on an aircraft, of no known cause
  double                jets{0};                               ///< how much of what earlier flights felt at this place of the plan is there again
  Vec3                  known{Vec3::Zero()};                   ///< N on the load: that, now
  double                stiff{0};                                ///< logarithm of how much stiffer the cables are than the model's
};

struct Body
{
  Vec3   p, v, n, w, m;  ///< centre, velocity, up, turning rate, torque of the rotors; world
  double f;              ///< thrust of the rotors by the file
};

struct Formation
{
  Vec3                p, v, w;
  Eigen::Quaterniond  q;
  std::array<Body, 4> uav;
};

struct Command
{
  std::array<Vec3, 4>   m;
  std::array<double, 4> f;
};

using Error = Eigen::Matrix<double, kX, 1>;

struct Model
{
  Vehicle c;
  double  stiffness{700.0};  ///< the mean of what it may be

  /// What the air does to the rotors of an aircraft that points along @p n when it blows @p against.
  static Vec3 rotorAir(const Unknown& o, const Vec3& n, const Vec3& against)
  {
    const Vec3 axial = against.dot(n) * n;
    return o.flap * (against - axial) + o.inflow * axial;
  }

  double tension(const Formation& x, const Unknown& o, int i, Vec3& s, Vec3& lever) const
  {
    const Body& a = x.uav[i];
    lever = x.q * c.load_hooks[i];
    const Vec3   along = x.p + lever - a.p + c.lever() * a.n;
    const Vec3   speed = x.v + x.w.cross(lever) - a.v + c.lever() * a.w.cross(a.n);
    const double length = along.norm(), stretch = length - c.cable_length - o.longer[i];
    s = along / length;
    return stretch > 0 ? std::max(0.0, std::exp(o.stiff) * stiffness * stretch + c.cable_damping * speed.dot(s)) : 0.0;
  }

  /// One step, with the forces at its start as the simulator has them.
  void step(Formation& x, const Command& u, const Unknown& o, double dt) const
  {
    Vec3 force = c.drag(c.load_area, x.v, o.wind) + o.push + o.jets * o.known, torque = Vec3::Zero();
    for (int i = 0; i < 4; ++i) {
      Body&        a = x.uav[i];
      Vec3         s, lever;
      const Vec3   pull = tension(x, o, i, s, lever) * s;
      force -= pull;
      torque -= lever.cross(pull);
      const Vec3 thrust = o.factor[i] * a.f * a.n;
      a.v += dt * ((thrust + pull + c.drag(c.uav_area, a.v, o.wind) + rotorAir(o, a.n, o.wind - a.v) + o.other[i]) / c.uav_mass - Vec3(0, 0, c.gravity));
      a.p += dt * a.v;
      const Vec3 turning = (o.factor[i] * a.m - c.lever() * a.n.cross(pull)) / c.uav_inertia.x();
      a.w += dt * turning;
      const Vec3 carried = a.w.cross(a.m);
      a.n = (a.n + dt * a.w.cross(a.n)).normalized();
      a.m += dt * ((u.m[i] - a.m) / c.rotor_lag + carried);
      a.f += dt / c.rotor_lag * (u.f[i] - a.f);
    }
    x.v += dt * (force / o.mass - Vec3(0, 0, c.gravity));
    x.p += dt * x.v;
    const Vec3 w = x.q.conjugate() * x.w, t = x.q.conjugate() * torque;
    const Vec3 later = w + dt * (t - w.cross(c.load_inertia.cwiseProduct(w))).cwiseQuotient(c.load_inertia);
    x.w = x.q * later;
    x.q = (turnBy(dt * x.w) * x.q).normalized();
  }
};

inline Error apart(const Formation& x, const Formation& r)
{
  Error e;
  e.segment<3>(0) = x.p - r.p, e.segment<3>(3) = x.v - r.v;
  e.segment<3>(6) = rotationVector(x.q * r.q.conjugate()), e.segment<3>(9) = x.w - r.w;
  for (int i = 0; i < 4; ++i) {
    const Body &a = x.uav[i], &b = r.uav[i];
    const Vec3  axis = b.n.cross(a.n);
    const double sine = axis.norm(), angle = std::atan2(sine, a.n.dot(b.n));
    e.segment<3>(of(i, 0)) = a.p - b.p, e.segment<3>(of(i, 3)) = a.v - b.v;
    e.segment<3>(of(i, 6)) = (sine > 1e-9 ? angle / sine : 1.0) * axis;
    e.segment<3>(of(i, 9)) = a.w - b.w, e.segment<3>(of(i, 12)) = a.m - b.m;
    e[of(i, 15)] = a.f - b.f;
  }
  return e;
}

inline Formation moved(const Formation& r, const Error& e)
{
  Formation x = r;
  x.p += e.segment<3>(0), x.v += e.segment<3>(3), x.q = turnBy(e.segment<3>(6)) * r.q, x.w += e.segment<3>(9);
  for (int i = 0; i < 4; ++i) {
    Body& a = x.uav[i];
    a.p += e.segment<3>(of(i, 0)), a.v += e.segment<3>(of(i, 3)), a.n = turnBy(e.segment<3>(of(i, 6))) * a.n;
    a.w += e.segment<3>(of(i, 9)), a.m += e.segment<3>(of(i, 12)), a.f += e[of(i, 15)];
  }
  return x;
}

/// The force on the load that no model explains, along the plan: the mean over earlier flights, every 20 ms from the start of the plan.
struct Profile
{
  std::vector<Vec3> force;

  static Profile load(const std::string& file)
  {
    Profile       p;
    std::ifstream in(file);
    for (Vec3 f; in >> f.x() >> f.y() >> f.z();) {
      p.force.push_back(f);
    }
    return p;
  }
  Vec3 at(double t) const
  {
    if (force.size() < 2) {
      return Vec3::Zero();
    }
    const double place = std::clamp(t / 0.02, 0.0, static_cast<double>(force.size() - 1) - 1e-9);
    const auto   n = static_cast<size_t>(place);
    return force[n] + (place - static_cast<double>(n)) * (force[n + 1] - force[n]);
  }
};

struct Nominal
{
  Formation x;
  Command   u;
};

/// The plan as motion of all bodies, at any time.
class Path
{
public:
  Path(const Model& model, const Plan& plan) : model_(model), plan_(plan)
  {
    for (int i = 0; i < 4; ++i) {
      ways_.emplace_back(model.c);
      ways_.back().follow(ownPath(model.c, plan, 0.0, i));
    }
  }

  Nominal at(double t) const
  {
    constexpr double h = 0.01;
    Nominal          now = bare(t);
    const Nominal    before = bare(t - h), after = bare(t + h);
    for (int i = 0; i < 4; ++i) {  // the commands run ahead of the rotors
      const Body &a = now.x.uav[i], &b = before.x.uav[i], &d = after.x.uav[i];
      now.u.m[i] = a.m + model_.c.rotor_lag * ((d.m - b.m) / (2 * h) - a.w.cross(a.m));
      now.u.f[i] = a.f + model_.c.rotor_lag * (d.f - b.f) / (2 * h);
    }
    return now;
  }

private:
  Nominal bare(double t) const
  {
    constexpr double step = FormationMpc::kStep;
    const double     end = plan_.duration(), inside = std::clamp(t, 0.0, end);
    const double     knot = std::floor(inside / step + 1e-6) * step;
    State            s = plan_.state(knot);
    if (inside - knot > 1e-9) {  // the plan's own dynamics between two knots, and no kink at the next one
      const State  on = FormationMpc::advance(s, plan_.input(knot + 1e-9), inside - knot, model_.c.still());
      const State  late = FormationMpc::advance(s, plan_.input(knot + 1e-9), step, model_.c.still());
      State        off = plan_.state(knot + step) - late;
      s = on + (inside - knot) / step * off;
    }
    normalize(s);
    Nominal n;
    n.x.p = part(s, at::position), n.x.v = part(s, at::velocity), n.x.q = attitude(s), n.x.w = n.x.q * part(s, at::body_rate);
    for (int i = 0; i < 4; ++i) {
      const Motion a = ways_[i].at(inside);
      Body&        b = n.x.uav[i];
      b.n = a.up, b.w = a.rate, b.v = a.velocity;
      b.p = a.centre + a.pull * (1 / model_.c.cable_stiffness - 1 / model_.stiffness);
      b.f = a.thrust;
      b.m = model_.c.uav_inertia.x() * a.spin_up + model_.c.lever() * a.up.cross(a.pull);
      b.m -= b.m.dot(b.n) * b.n;
    }
    return n;
  }

  Model                  model_;
  Plan                   plan_;
  std::vector<WholeBody> ways_;
};

}  // namespace slung_load::lab::koopman
