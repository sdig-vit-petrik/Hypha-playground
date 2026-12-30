#pragma once

/// @file
/// The whole system as it is: the load, four cables that stretch, and four aircraft as rigid bodies whose rotors lag. What a flight
/// has that no file knows is `Unknown`, and enters the model like a state, so that a gain can be made for it as well.
///
/// The heading of an aircraft is left out: its errors are written in the frame that the reference carries along without turning about its own z.

#include "slung_load/error_state.h"
#include "slung_load/rotors.h"
#include "slung_load/state.h"
#include "slung_load/vehicle.h"

#include <array>

namespace slung_load::lab::whole {

struct Body
{
  Vec3               p{Vec3::Zero()}, v{Vec3::Zero()};
  Eigen::Quaterniond q{Eigen::Quaterniond::Identity()};
  Vec3               w{Vec3::Zero()};  ///< body
};

struct Pushing  ///< of the rotors of one aircraft, in its frame
{
  double thrust{0};
  Vec3   torque{Vec3::Zero()};
};

struct World
{
  Body                   load;
  std::array<Body, 4>    uav;
  std::array<Pushing, 4> push;
};

/// What no file knows. Constants, or slow.
struct Unknown
{
  double                mass{0};                 ///< of the load, over that of the file, as a part of it
  Vec3                  wind{Vec3::Zero()};
  Vec3                  force{Vec3::Zero()};     ///< on the load, that nothing else explains, N
  double                soft{0};                 ///< 1 / stiffness less 1 / kStiffness, m/N
  std::array<double, 4> longer{};                ///< of each cable, m
  std::array<Vec3, 4>   shove{Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};  ///< on each aircraft, that nothing else explains, N, world:
                                                                                            ///< most of it is a thrust that points not quite where its estimator says
};

inline constexpr double kStiffness = 720.0;  ///< N/m, in the middle of what a cable may have (by its inverse)

inline constexpr int kLoad = 12, kUav = 13, kX = kLoad + 4 * kUav, kP = 24, kU = 16 - 4;  // u: thrust and the torque about x and y
using Error = Eigen::Matrix<double, kX, 1>;
using Commands = Eigen::Matrix<double, kU, 1>;
using Params = Eigen::Matrix<double, kP, 1>;
constexpr int uavAt(int i) { return kLoad + kUav * i; }

inline Params vectorOf(const Unknown& d)
{
  Params v;
  v << d.mass, d.wind, d.force, d.soft, d.longer[0], d.longer[1], d.longer[2], d.longer[3], d.shove[0], d.shove[1], d.shove[2], d.shove[3];
  return v;
}
inline Unknown unknownOf(const Params& v)
{
  return {v[0], v.segment<3>(1), v.segment<3>(4), v[7], {v[8], v[9], v[10], v[11]},
          {v.segment<3>(12), v.segment<3>(15), v.segment<3>(18), v.segment<3>(21)}};
}

struct Pull
{
  Vec3   direction;  ///< from the aircraft's hook to the load's
  double tension, length;
};

/// What is left of the formation.
struct Left
{
  int  without{-1};   ///< the aircraft that carries nothing any more, or -1
  bool hangs{false};  ///< its rotors have stopped, and it hangs on its cable below the load; else the cable is cut and it flies
  double part{0};     ///< by how much its cable still holds: only for the way from four to three, before the flight
};

class Model
{
public:
  explicit Model(const Vehicle& vehicle, const Left& left = {}) : vehicle_(vehicle), left_(left) {}
  const Vehicle& vehicle() const { return vehicle_; }
  const Left&    left() const { return left_; }
  bool           holds(int i) const { return i != left_.without; }

  Pull pull(const Body& load, const Body& uav, int i, const Unknown& d, bool slack = true) const
  {
    const double part = this->holds(i) ? 1.0 : left_.part;
    if (part == 0) {
      return {Vec3::UnitZ(), 0.0, vehicle_.cable_length};
    }
    const Vec3   lever = load.q * vehicle_.load_hooks[i], hook = uav.q * vehicle_.uav_hook;
    const Vec3   along = load.p + lever - uav.p - hook;
    const Vec3   speed = load.v + (load.q * load.w).cross(lever) - uav.v - (uav.q * uav.w).cross(hook);
    const double length = along.norm(), stretch = length - vehicle_.cable_length - d.longer[i];
    const Vec3   direction = along / length;
    const double tension = part * (stretch / (1 / kStiffness + d.soft) + vehicle_.cable_damping * speed.dot(direction));
    return {direction, slack && stretch < 0 ? 0.0 : (slack ? std::max(0.0, tension) : tension), length};
  }

  struct Rate
  {
    Vec3 p, v, w, turn;  ///< turn: body rate
  };
  struct Rates
  {
    Rate                   load;
    std::array<Rate, 4>    uav;
    std::array<Pushing, 4> push;
  };

  /// @p command: thrust and torque about x and y of each aircraft.
  Rates rates(const World& x, const Commands& command, const Unknown& d, bool slack = true) const
  {
    Rates        r;
    const double mass = vehicle_.load_mass * (1 + d.mass);
    Vec3         force = vehicle_.drag(vehicle_.load_area, x.load.v, d.wind) + d.force, torque = Vec3::Zero();
    const Vec3   down(0, 0, -vehicle_.gravity);
    if (left_.hangs) {  // the pull of an aircraft that hangs is a force like any other, but it acts where its cable is tied
      torque += vehicle_.load_hooks[left_.without].cross(x.load.q.conjugate() * d.force);
    }
    for (int i = 0; i < 4; ++i) {
      const Body& b = x.uav[i];
      const Pull  line = pull(x.load, b, i, d, slack);
      const Vec3  on = line.tension * line.direction;
      force -= on;
      torque -= vehicle_.load_hooks[i].cross(x.load.q.conjugate() * on);
      const Vec3 turn = x.push[i].torque + vehicle_.uav_hook.cross(b.q.conjugate() * on) - b.w.cross(vehicle_.uav_inertia.cwiseProduct(b.w));
      r.uav[i] = {b.v,
                  down + (b.q * Vec3(0, 0, x.push[i].thrust) + on + vehicle_.drag(vehicle_.uav_area, b.v, d.wind) + d.shove[i]) / vehicle_.uav_mass,
                  turn.cwiseQuotient(vehicle_.uav_inertia), b.w};
      r.push[i].thrust = (command[3 * i] - x.push[i].thrust) / vehicle_.rotor_lag;
      r.push[i].torque = Vec3(command[3 * i + 1] - x.push[i].torque.x(), command[3 * i + 2] - x.push[i].torque.y(), 0) / vehicle_.rotor_lag;
      r.push[i].torque.z() = -x.push[i].torque.z() / vehicle_.rotor_lag;
    }
    torque -= x.load.w.cross(vehicle_.load_inertia.cwiseProduct(x.load.w));
    r.load = {x.load.v, down + force / mass, torque.cwiseQuotient(vehicle_.load_inertia), x.load.w};
    return r;
  }

  static World along(const World& x, const Rates& r, double dt)
  {
    World      y;
    const auto go = [dt](const Body& b, const Rate& s) {
      return Body{b.p + dt * s.p, b.v + dt * s.v, b.q * turnBy(dt * s.turn), b.w + dt * s.w};
    };
    y.load = go(x.load, r.load);
    for (int i = 0; i < 4; ++i) {
      y.uav[i] = go(x.uav[i], r.uav[i]);
      y.push[i] = {x.push[i].thrust + dt * r.push[i].thrust, x.push[i].torque + dt * r.push[i].torque};
    }
    return y;
  }

  /// The midpoint rule: at 1 to 2.5 ms good to a micrometre for these cables.
  World step(const World& x, const Commands& u, const Unknown& d, double dt, int count = 1, bool slack = true) const
  {
    World y = x;
    for (int k = 0; k < count; ++k) {
      const double h = dt / count;
      y = along(y, rates(along(y, rates(y, u, d, slack), h / 2), u, d, slack), h);
    }
    return y;
  }

private:
  Vehicle vehicle_;
  Left    left_;
};

/// The turn of an aircraft about its own z against the reference, and the rest of the difference, as a vector without z.
struct Tilt
{
  Eigen::Quaterniond heading;
  Vec3               off;
};
inline Tilt tiltOf(const Eigen::Quaterniond& q, const Eigen::Quaterniond& reference)
{
  const Eigen::Quaterniond e = reference.conjugate() * q;
  const double             n = std::hypot(e.w(), e.z());
  const Eigen::Quaterniond heading = n > 1e-6 ? Eigen::Quaterniond(e.w() / n, 0, 0, e.z() / n) : Eigen::Quaterniond::Identity();
  return {heading, rotationVector(e * heading.conjugate())};
}

inline Error errorOf(const World& x, const World& r)
{
  Error e;
  e.segment<3>(0) = x.load.p - r.load.p;
  e.segment<3>(3) = x.load.v - r.load.v;
  e.segment<3>(6) = rotationVector(r.load.q.conjugate() * x.load.q);
  e.segment<3>(9) = x.load.w - r.load.w;
  for (int i = 0; i < 4; ++i) {
    const int  a = uavAt(i);
    const Tilt tilt = tiltOf(x.uav[i].q, r.uav[i].q);
    e.segment<3>(a) = x.uav[i].p - r.uav[i].p;
    e.segment<3>(a + 3) = x.uav[i].v - r.uav[i].v;
    e.segment<2>(a + 6) = tilt.off.head<2>();
    e.segment<2>(a + 8) = (tilt.heading * x.uav[i].w - r.uav[i].w).head<2>();
    e[a + 10] = x.push[i].thrust - r.push[i].thrust;
    e.segment<2>(a + 11) = (tilt.heading * x.push[i].torque - r.push[i].torque).head<2>();
  }
  return e;
}

inline World moved(const World& r, const Error& e)
{
  World x = r;
  x.load.p += e.segment<3>(0);
  x.load.v += e.segment<3>(3);
  x.load.q = r.load.q * turnBy(e.segment<3>(6));
  x.load.w += e.segment<3>(9);
  for (int i = 0; i < 4; ++i) {
    const int a = uavAt(i);
    x.uav[i].p += e.segment<3>(a);
    x.uav[i].v += e.segment<3>(a + 3);
    x.uav[i].q = r.uav[i].q * turnBy(Vec3(e[a + 6], e[a + 7], 0));
    x.uav[i].w.head<2>() += e.segment<2>(a + 8);
    x.push[i].thrust += e[a + 10];
    x.push[i].torque.head<2>() += e.segment<2>(a + 11);
  }
  return x;
}

}  // namespace slung_load::lab::whole
