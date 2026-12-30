#pragma once

/// @file
/// Rig: a load below any number of aircraft, with the physics of src/plant.cpp but no MuJoCo: rigid bodies, cables that are
/// springs and dampers and only pull, rotors whose speed lags, quadratic drag. For the study of the dynamics: every cable can
/// have its own length, stiffness and hook, and can be cut. About 1 us per step for four aircraft.
///
/// The state is flat: 13 values of each body (position, attitude w x y z, velocity in the world, rate in the body), the load
/// first, then the four rotor speeds of each aircraft. The error state has 12 of each body (the attitude as a turn in the body).

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <vector>

namespace slung_load::lab {

using Vec3 = Eigen::Vector3d;
using Quat = Eigen::Quaterniond;

struct Rig
{
  struct Craft
  {
    double mass{4.0};
    Vec3   inertia{0.05, 0.05, 0.09};
    Vec3   hook{0, 0, -0.15};     ///< on the aircraft, body
    Vec3   load_hook{0, 0, 0};    ///< on the load, body
    double length{3.0}, stiffness{500.0}, damping{20.0};
    double strength{1.0};         ///< of the rotors
    bool   cut{false};            ///< the cable
  };
  double             gravity{9.81};
  double             load_mass{2.0};
  Vec3               load_inertia{0.06, 0.06, 0.12};
  double             arm{0.25}, rotor_max{27.5}, yaw_ratio{0.016}, speed_max{800.0}, lag{0.03};
  double             air{1.225}, load_area{0.10}, craft_area{0.05};
  Vec3               wind{Vec3::Zero()}, push{Vec3::Zero()};  ///< on the load, N
  std::vector<Craft> craft;

  int count() const { return static_cast<int>(craft.size()); }
  int states() const { return 13 * (count() + 1) + 4 * count(); }
  int errors() const { return 12 * (count() + 1) + 4 * count(); }
  int inputs() const { return 4 * count(); }

  static Quat quat(const double* b) { return {b[3], b[4], b[5], b[6]}; }
  static Vec3 vec(const double* p) { return {p[0], p[1], p[2]}; }

  double thrustOf(double speed) const { return rotor_max * speed * speed / (speed_max * speed_max); }
  double speedOf(double thrust) const { return speed_max * std::sqrt(std::max(0.0, thrust) / rotor_max); }

  struct Line
  {
    Vec3   direction;  ///< from the aircraft's hook to the load's
    double length, tension;
  };
  Line line(const double* x, int i) const
  {
    const Craft&  c = craft[i];
    const double *l = x, *u = x + 13 * (i + 1);
    const Quat    ql = quat(l), qu = quat(u);
    const Vec3    lever = ql * c.load_hook, hook = qu * c.hook;
    const Vec3    along = vec(l) + lever - vec(u) - hook;
    const Vec3    speed = vec(l + 7) + (ql * vec(l + 10)).cross(lever) - vec(u + 7) - (qu * vec(u + 10)).cross(hook);
    const double  length = along.norm(), stretch = length - c.length;
    const Vec3    direction = along / std::max(length, 1e-9);
    const double  pull = c.stiffness * stretch + c.damping * speed.dot(direction);
    return {direction, length, !c.cut && stretch > 0 ? std::max(0.0, pull) : 0.0};
  }

  Vec3 drag(double area, const Vec3& velocity) const
  {
    const Vec3 against = wind - velocity;
    return 0.5 * air * area * against.norm() * against;
  }

  /// Accelerations of all bodies: 6 of each, linear in the world and angular in the body; from the rotor speeds as they are.
  void accelerations(const double* x, double* a) const
  {
    const Quat ql = quat(x);
    Vec3       force = push + drag(load_area, vec(x + 7)), torque = Vec3::Zero();
    for (int i = 0; i < count(); ++i) {
      const Craft&  c = craft[i];
      const double *u = x + 13 * (i + 1), *speeds = x + 13 * (count() + 1) + 4 * i;
      const Quat    q = quat(u);
      const Line    cable = line(x, i);
      const Vec3    pull = cable.tension * cable.direction;
      double        t[4];
      for (int r = 0; r < 4; ++r) {
        t[r] = c.strength * thrustOf(speeds[r]);
      }
      const double place = arm / std::sqrt(2.0);
      const Vec3   turn(place * (t[0] + t[1] - t[2] - t[3]), -place * (t[0] - t[1] - t[2] + t[3]),
                        yaw_ratio * (t[0] - t[1] + t[2] - t[3]));
      const Vec3   f = q * Vec3(0, 0, t[0] + t[1] + t[2] + t[3]) + pull + drag(craft_area, vec(u + 7));
      const Vec3   w = vec(u + 10);
      const Vec3   m = turn + c.hook.cross(q.conjugate() * pull) - w.cross(c.inertia.cwiseProduct(w));
      Eigen::Map<Vec3>(a + 6 * (i + 1)) = f / c.mass - Vec3(0, 0, gravity);
      Eigen::Map<Vec3>(a + 6 * (i + 1) + 3) = m.cwiseQuotient(c.inertia);
      force -= pull;
      torque -= c.load_hook.cross(ql.conjugate() * pull);
    }
    const Vec3 w = vec(x + 10);
    Eigen::Map<Vec3>(a + 0) = force / load_mass - Vec3(0, 0, gravity);
    Eigen::Map<Vec3>(a + 3) = (torque - w.cross(load_inertia.cwiseProduct(w))).cwiseQuotient(load_inertia);
  }

  static Quat exponential(const Vec3& turn)
  {
    const double angle = turn.norm();
    return angle < 1e-12 ? Quat(1, 0.5 * turn.x(), 0.5 * turn.y(), 0.5 * turn.z()).normalized()
                         : Quat(Eigen::AngleAxisd(angle, turn / angle));
  }
  static Vec3 logarithm(const Quat& q)
  {
    const double s = q.vec().norm(), sign = q.w() < 0 ? -1.0 : 1.0;
    return s < 1e-12 ? Vec3(2 * sign * q.vec()) : Vec3(2 * sign * std::atan2(s, std::abs(q.w())) / s * q.vec());
  }

  /// One step as MuJoCo does it: first the rotors, then forces, then speeds, then places with the new speeds.
  void step(double* x, const double* commands, double dt) const
  {
    const int bodies = count() + 1;
    double    a[6 * 17];
    const double keep = lag > 0 ? std::exp(-dt / lag) : 0.0;
    for (int k = 0; k < 4 * count(); ++k) {
      double&      speed = x[13 * bodies + k];
      const double wanted = speedOf(commands[k]);
      speed = wanted + (speed - wanted) * keep;
    }
    accelerations(x, a);
    for (int b = 0; b < bodies; ++b) {
      double* s = x + 13 * b;
      for (int k = 0; k < 3; ++k) {
        s[7 + k] += dt * a[6 * b + k];
        s[10 + k] += dt * a[6 * b + 3 + k];
      }
      for (int k = 0; k < 3; ++k) {
        s[k] += dt * s[7 + k];
      }
      const Quat q = (quat(s) * exponential(dt * vec(s + 10))).normalized();
      s[3] = q.w(), s[4] = q.x(), s[5] = q.y(), s[6] = q.z();
    }
  }

  void plus(const double* x, const double* e, double* out) const
  {
    const int bodies = count() + 1;
    for (int b = 0; b < bodies; ++b) {
      const double *s = x + 13 * b, *d = e + 12 * b;
      double*       o = out + 13 * b;
      const Quat    q = (quat(s) * exponential(vec(d + 3))).normalized();
      for (int k = 0; k < 3; ++k) {
        o[k] = s[k] + d[k], o[7 + k] = s[7 + k] + d[6 + k], o[10 + k] = s[10 + k] + d[9 + k];
      }
      o[3] = q.w(), o[4] = q.x(), o[5] = q.y(), o[6] = q.z();
    }
    for (int k = 0; k < 4 * count(); ++k) {
      out[13 * bodies + k] = x[13 * bodies + k] + e[12 * bodies + k];
    }
  }
  /// y less x, as an error state at x.
  void minus(const double* y, const double* x, double* e) const
  {
    const int bodies = count() + 1;
    for (int b = 0; b < bodies; ++b) {
      const double *s = x + 13 * b, *t = y + 13 * b;
      double*       d = e + 12 * b;
      const Vec3    turn = logarithm(quat(s).conjugate() * quat(t));
      for (int k = 0; k < 3; ++k) {
        d[k] = t[k] - s[k], d[3 + k] = turn[k], d[6 + k] = t[7 + k] - s[7 + k], d[9 + k] = t[10 + k] - s[10 + k];
      }
    }
    for (int k = 0; k < 4 * count(); ++k) {
      e[12 * bodies + k] = y[13 * bodies + k] - x[13 * bodies + k];
    }
  }
};

/// What an aircraft is to do at one moment: its middle, not its hook.
struct Want
{
  Vec3 centre, velocity, acceleration, pull;  ///< pull: of the cable on the aircraft, planned
  Vec3 up, rate, spin_up;                     ///< world
};

/// The tracker of src/uav_controller.cpp without what it learns, and with a share of the measured pull in the force.
struct Tracker
{
  double position{8}, velocity{5}, tilt{220}, tilt_rate{26}, heading_rate{4};
  double share{0};          ///< of (measured - planned) pull that the thrust makes up for; 0 as today
  bool   moment{true};      ///< the torque makes up for the measured pull at the hook
  bool   limits{true};

  void step(const Rig& rig, int i, const double* x, const Want& want, const Rig::Line& felt, double* out) const
  {
    const Rig::Craft& c = rig.craft[i];
    const double*     s = x + 13 * (i + 1);
    const Quat        q = Rig::quat(s);
    const Vec3        up = q * Vec3::UnitZ(), w = Rig::vec(s + 10);
    const Vec3        measured = felt.tension * felt.direction;
    const Vec3 a = want.acceleration + position * (want.centre - Rig::vec(s)) + velocity * (want.velocity - Rig::vec(s + 7));
    Vec3       force = c.mass * (a + Vec3(0, 0, rig.gravity)) - want.pull - share * (measured - want.pull);
    if (limits) {
      force.z() = std::max(force.z(), 10.0);
      force.head<2>() *= std::min(1.0, 5.67 * force.z() / std::max(force.head<2>().norm(), 1e-9));
    }
    const Vec3   wanted = force.normalized(), axis = up.cross(wanted);
    const double sine = axis.norm();
    const Vec3   error = sine > 1e-9 ? Vec3(std::atan2(sine, up.dot(wanted)) / sine * (q.conjugate() * axis)) : Vec3(Vec3::Zero());
    Vec3         spin = tilt * error + tilt_rate * (q.conjugate() * want.rate - w) + q.conjugate() * want.spin_up;
    spin.z() = 0;
    Vec3 torque = c.inertia.cwiseProduct(spin) + w.cross(c.inertia.cwiseProduct(w)) -
                  c.hook.cross(q.conjugate() * (moment ? measured : want.pull));
    torque.z() = std::clamp(-c.inertia.z() * heading_rate * w.z(), -0.1, 0.1);
    allocate(rig, force.dot(up), torque, out);
  }

  /// src/rotors.cpp
  static void allocate(const Rig& rig, double thrust, const Vec3& torque, double* out)
  {
    constexpr double forward[4]{1, -1, -1, 1}, left[4]{1, 1, -1, -1}, sense[4]{1, -1, 1, -1};
    const double     place = rig.arm / std::sqrt(2.0), most = rig.rotor_max;
    double           tilt[4], low = 1e9, high = -1e9;
    for (int r = 0; r < 4; ++r) {
      tilt[r] = (left[r] * torque.x() - forward[r] * torque.y()) / (4 * place);
      low = std::min(low, tilt[r]), high = std::max(high, tilt[r]);
    }
    const double part = std::min(1.0, most / std::max(high - low, 1e-9));
    const double base = std::clamp(thrust / 4, -part * low, std::max(-part * low, most - part * high));
    const double yaw = torque.z() / (4 * rig.yaw_ratio);
    double       yaw_part = 1.0;
    for (int r = 0; r < 4; ++r) {
      out[r] = std::clamp(base + part * tilt[r], 0.0, most);
      const double change = yaw * sense[r], room = change > 0 ? most - out[r] : out[r];
      yaw_part = std::min(yaw_part, room / std::max(std::abs(change), 1e-9));
    }
    for (int r = 0; r < 4; ++r) {
      out[r] += yaw_part * yaw * sense[r];
    }
  }
};

}  // namespace slung_load::lab
