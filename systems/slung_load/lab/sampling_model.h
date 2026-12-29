#pragma once

/// @file
/// A model of the load, four aircraft and cables that only pull, for many flights at once, with the feedback law inside.
///
/// T is one number or a vector of floats, one flight in each lane: the same code flies the aircraft (double), is linearised for
/// the gains (double) and flies ahead for the plan (sixteen floats). Aircraft have no heading: where they push is a direction.

#include "slung_load/vehicle.h"

#include <array>
#include <cmath>

namespace slung_load::lab::ahead {

template <class T> T least(T a, T b) { return __builtin_elementwise_min(a, b); }
template <class T> T most(T a, T b) { return __builtin_elementwise_max(a, b); }
template <class T> T root(T a) { return __builtin_elementwise_sqrt(a); }
template <class T> T num(double v) { return T(static_cast<float>(v)); }
template <> inline double num<double>(double v) { return v; }

template <class T>
struct V3
{
  T x, y, z;

  static V3 zero() { return {num<T>(0), num<T>(0), num<T>(0)}; }
  static V3 of(const Vec3& v) { return {num<T>(v.x()), num<T>(v.y()), num<T>(v.z())}; }
  V3  operator+(const V3& b) const { return {x + b.x, y + b.y, z + b.z}; }
  V3  operator-(const V3& b) const { return {x - b.x, y - b.y, z - b.z}; }
  V3  operator*(T s) const { return {x * s, y * s, z * s}; }
  V3& operator+=(const V3& b) { return *this = *this + b; }
  V3& operator-=(const V3& b) { return *this = *this - b; }
  T   dot(const V3& b) const { return x * b.x + y * b.y + z * b.z; }
  V3  cross(const V3& b) const { return {y * b.z - z * b.y, z * b.x - x * b.z, x * b.y - y * b.x}; }
  T   norm() const { return root(this->dot(*this) + num<T>(1e-12)); }
};

template <class T>
struct Turn  ///< a quaternion
{
  T w, x, y, z;

  V3<T> operator*(const V3<T>& v) const
  {
    const V3<T> q{x, y, z}, t = q.cross(v) * num<T>(2);
    return v + t * w + q.cross(t);
  }
  V3<T> back(const V3<T>& v) const { return Turn{w, -x, -y, -z} * v; }
  Turn  spun(const V3<T>& half) const  ///< by twice @p half, in its own frame
  {
    Turn r{w - x * half.x - y * half.y - z * half.z, x + w * half.x + y * half.z - z * half.y,
           y + w * half.y + z * half.x - x * half.z, z + w * half.z + x * half.y - y * half.x};
    const T s = num<T>(1) / root(r.w * r.w + r.x * r.x + r.y * r.y + r.z * r.z);
    return {r.w * s, r.x * s, r.y * s, r.z * s};
  }
};

template <class T>
struct Craft
{
  V3<T> p, v, u, w;  ///< centre, velocity, the way the rotors push, rate; world
  T     f;           ///< thrust that the rotors give now, N
  V3<T> t;           ///< torque that they give now, world
};

template <class T>
struct World
{
  V3<T>                   p, v, w;  ///< the load; w in its own frame
  Turn<T>                 q;
  std::array<Craft<T>, 4> a;
};

/// What the vehicle and the day are, as far as known. The same for all lanes.
struct Air
{
  double              load_mass, drag_load, drag_uav, stiffness{700};
  Vec3                wind{Vec3::Zero()};
  Vec3                load_push{Vec3::Zero()};  ///< N, only to linearise
  double              rotor_drag{0}, inflow{0};  ///< N per m/s against an aircraft: in the plane of its rotors, along them (at hover speed)
  bool                alone{false};              ///< every aircraft by itself: the gains are for four cables
  std::array<double, 4> whole{1, 1, 1, 1};              ///< 0 for a cable that has broken
  double              trust{1};                  ///< in where the load is: with none the aircraft keep to their own places
  double              internal{0};               ///< N, by which the cables 1 and 3 would pull too much for good
  std::array<Vec3, 4> push{Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};  ///< N on each aircraft beyond its drag
};

inline constexpr int    kN = 12 + 4 * 16, kM = 12;  ///< states and inputs of the linear model

/// The reference at one instant, and the gains there.
struct Wish
{
  Vec3               p, v, w, acc;
  Eigen::Quaterniond q;
  struct One
  {
    Vec3 c, v, acc, up, rate, spin_up, pull;
  };
  std::array<One, 4>                                   a;
  const float*                                         gain{nullptr};  ///< kM rows of kN
  Eigen::Matrix<float, kM, 1>                          more{Eigen::Matrix<float, kM, 1>::Zero()};  ///< N, on top
};

/// How the reference is moved: the formation as a whole, wider, and each aircraft by itself.
template <class T>
struct Shift
{
  V3<T>                p, v, a;
  std::array<V3<T>, 4> up, uv, ua;
  T                    look;  ///< 1: the load is looked at; 0: each aircraft keeps to its own part of the reference
};

struct Tuning
{
  double tilt{220}, tilt_rate{26};
  double slack_p{14}, slack_v{7};      ///< of an aircraft whose cable is slack
  double free_room{0.05}, taut_room{1.0};  ///< m, the load may be from the plan before the formation gives way and follows it
  double band{0.06};                   ///< m short of taut, over which a cable counts less and less
  double up_least{10}, aside_most{5.67};
  double closing{0.02};                ///< m, that an aircraft goes higher than it needs to make its cable taut
  double internal{0.5};                ///< N against each N by which the pair of cables 1 and 3 pulls more than planned against 2 and 4
  double torque_most{5.0};
  bool   follow{true};
};

template <class T>
struct Command
{
  std::array<V3<T>, 4> force, torque;
  std::array<T, 4>     thrust;
  T                    taut;     ///< 0 to 1, the mean of the cables
  T                    against;  ///< N, by which the cables 1 and 3 pull more than planned against 2 and 4
};

template <class T>
struct Cable
{
  V3<T> pull;  ///< on the aircraft
  T     length, tension;
};

struct Rig  ///< the vehicle, in the numbers the model wants
{
  explicit Rig(const Vehicle& v)
    : g(v.gravity), length(v.cable_length), damping(v.cable_damping), m(v.uav_mass), inertia(v.uav_inertia.x()), lever(v.lever()),
      lag(v.rotor_lag), place(v.arm / std::sqrt(2.0)), rotor_most(v.rotor_max), load_mass(v.load_mass), load_inertia(v.load_inertia), hooks(v.load_hooks)
  {}
  double              g, length, damping, m, inertia, lever, lag, place, rotor_most, load_mass;
  Vec3                load_inertia;
  std::array<Vec3, 4> hooks;
};

template <class T>
Cable<T> cableOf(const Rig& rig, const Air& air, const World<T>& s, int i, const V3<T>& arm, const V3<T>& load_w)
{
  const Craft<T>& a = s.a[i];
  const T         l = num<T>(rig.lever);
  const V3<T>     along = s.p + arm - a.p + a.u * l;
  const V3<T>     speed = s.v + load_w.cross(arm) - a.v + a.w.cross(a.u) * l;
  const T         d = along.norm(), stretch = d - num<T>(rig.length);
  const V3<T>     dir = along * (num<T>(1) / d);
  const T gate = num<T>(air.whole[i]) * least(num<T>(1), most(num<T>(0), stretch * num<T>(1000)));
  const T tension = gate * most(num<T>(0), num<T>(air.stiffness) * stretch + num<T>(rig.damping) * speed.dot(dir));
  return {dir * tension, d, tension};
}

template <class T>
V3<T> airOn(const Air& air, const V3<T>& v, double area)
{
  const V3<T> against = V3<T>::of(air.wind) - v;
  return against * (against.norm() * num<T>(area));
}

/// What the air does to an aircraft: drag of the body, of the rotors, and the thrust they lose by flying into their own way.
template <class T>
V3<T> airOnCraft(const Rig& rig, const Air& air, const Craft<T>& a)
{
  const V3<T> against = V3<T>::of(air.wind) - a.v;
  const T     along = against.dot(a.u), speed = root(most(num<T>(0), a.f) * num<T>(1 / (rig.m * rig.g)));
  return against * (against.norm() * num<T>(air.drag_uav) + num<T>(air.rotor_drag)) + a.u * (along * (speed * num<T>(4 * air.inflow) - num<T>(air.rotor_drag)));
}

/// The errors of the linear model, in its order: of the load p, v, turn, w; of each aircraft p, v, up, w, thrust, torque.
template <class T>
std::array<T, kN> errorsOf(const Rig& rig, const Wish& r, const World<T>& s, const V3<T>& dp, const V3<T>& dv, const std::array<V3<T>, 4>& ep,
                           const std::array<V3<T>, 4>& ev)
{
  std::array<T, kN> e;
  const auto        put = [&](int at, const V3<T>& v) { e[at] = v.x, e[at + 1] = v.y, e[at + 2] = v.z; };
  put(0, dp), put(3, dv);
  // the turn from the wanted attitude to this one, in the wanted frame, as twice the vector part
  const T w0 = num<T>(r.q.w()), x0 = num<T>(-r.q.x()), y0 = num<T>(-r.q.y()), z0 = num<T>(-r.q.z());
  const T w = w0 * s.q.w - x0 * s.q.x - y0 * s.q.y - z0 * s.q.z;
  const T two = most(num<T>(-1), least(num<T>(1), w * num<T>(1e6))) * num<T>(2);
  put(6, {(w0 * s.q.x + x0 * s.q.w + y0 * s.q.z - z0 * s.q.y) * two, (w0 * s.q.y + y0 * s.q.w + z0 * s.q.x - x0 * s.q.z) * two,
          (w0 * s.q.z + z0 * s.q.w + x0 * s.q.y - y0 * s.q.x) * two});
  put(9, s.w - V3<T>::of(r.w));
  for (int i = 0; i < 4; ++i) {
    const auto&     o = r.a[i];
    const Craft<T>& a = s.a[i];
    const int       at = 12 + 16 * i;
    put(at, ep[i]), put(at + 3, ev[i]);
    put(at + 6, a.u - V3<T>::of(o.up)), put(at + 9, a.w - V3<T>::of(o.rate));
    e[at + 12] = a.f - num<T>((rig.m * (o.acc + Vec3(0, 0, rig.g)) - o.pull).norm());
    put(at + 13, a.t - V3<T>::of(Vec3(rig.inertia * o.spin_up + rig.lever * o.up.cross(o.pull))));
  }
  return e;
}

/// The feedback law: LQR on the whole formation while the cables are taut; an aircraft whose cable is slack keeps its place in
/// the formation by itself, and the formation gives way to a load that flies.
template <class T>
Command<T> decide(const Rig& rig, const Tuning& k, const Wish& r, const World<T>& s, const Shift<T>& shift, const std::array<Cable<T>, 4>& cables,
                  const Air& air)
{
  Command<T>       c;
  std::array<T, 4> taut;
  c.taut = num<T>(0);
  for (int i = 0; i < 4; ++i) {
    // by its length or by what it pulls, whichever is surer: a length is known to some cm only
    taut[i] = least(num<T>(1), most(cables[i].tension, most(num<T>(0), (cables[i].length - num<T>(rig.length - k.band)) * num<T>(1 / k.band)))) * num<T>(air.whole[i]);
    c.taut += taut[i] * num<T>(0.25);
  }
  V3<T> dp = s.p - V3<T>::of(r.p) - shift.p, dv = s.v - V3<T>::of(r.v) - shift.v;
  const T trust = shift.look * num<T>(air.trust);
  dp = dp * trust, dv = dv * trust;
  // the reference is dragged along by a load that is too far off
  V3<T> drag_p = V3<T>::zero(), drag_v = drag_p, drag_a = drag_p;
  if (k.follow) {
    const T room = num<T>(k.free_room) + c.taut * num<T>(k.taut_room - k.free_room);
    const T part = most(num<T>(0), num<T>(1) - room / most(dp.norm(), num<T>(1e-3)));
    drag_p = dp * part, drag_v = dv * part;
    drag_a.z = -(num<T>(1) - c.taut) * part * num<T>(rig.g);
    dp -= drag_p, dv -= drag_v;
  }
  // ep, ev: what the gains are told. An aircraft whose cable is slack counts as if it were where the load wants it, else the
  // others would hold the load where it is. By itself it goes there (lone).
  std::array<V3<T>, 4> ep, ev, lone_p, lone_v;
  for (int i = 0; i < 4; ++i) {
    const V3<T> to_p = s.a[i].p - V3<T>::of(r.a[i].c) - shift.p - drag_p - shift.up[i], to_v = s.a[i].v - V3<T>::of(r.a[i].v) - shift.v - drag_v - shift.uv[i];
    if (k.follow) {
      lone_p[i] = to_p - dp, lone_v[i] = to_v - dv;
      lone_p[i].z -= num<T>(k.closing);
      const T slack = num<T>(1) - taut[i];
      ep[i] = to_p * taut[i] + dp * slack, ev[i] = to_v * taut[i] + dv * slack;
    } else {
      lone_p[i] = ep[i] = to_p, lone_v[i] = ev[i] = to_v;
    }
  }
  std::array<T, kN> e = errorsOf(rig, r, s, dp, dv, ep, ev);
  for (int n = 6; n < 12; ++n) {
    e[n] = e[n] * trust;
  }
  // Four cables, three forces and three torques: what the pairs of opposite cables pull against each other moves nothing, so the
  // gains hardly see it, and yet it is what lets two of them go slack.
  T against = num<T>(0);
  for (int i = 0; i < 4; ++i) {
    against += (cables[i].tension - num<T>(r.a[i].pull.norm())) * num<T>(i % 2 == 0 ? 0.25 : -0.25);
  }
  c.against = most(num<T>(-10), least(num<T>(10), against));
  against = (c.against * num<T>(k.internal) + num<T>(air.internal)) * c.taut;
  const T one = num<T>(1), m = num<T>(rig.m), l = num<T>(rig.lever);
  for (int i = 0; i < 4; ++i) {
    const auto&     o = r.a[i];
    const Craft<T>& a = s.a[i];
    // all three rows at once: a sum of its own for each keeps the processor busy while it waits for the last addition
    const float *row_x = r.gain + 3 * i * kN, *row_y = row_x + kN, *row_z = row_y + kN;
    T            x = T(r.more[3 * i]), y = T(r.more[3 * i + 1]), z = T(r.more[3 * i + 2]);
    for (int n = 0; n < kN; ++n) {
      const T by = e[n];
      x -= by * row_x[n], y -= by * row_y[n], z -= by * row_z[n];
    }
    const V3<T> together{x, y, z};
    const V3<T> alone = (lone_p[i] * num<T>(-k.slack_p) - lone_v[i] * num<T>(k.slack_v)) * m;
    const T     share = air.alone ? num<T>(0) : taut[i];
    V3<T> force = V3<T>::of(Vec3(rig.m * (o.acc + Vec3(0, 0, rig.g)) - air.push[i])) - airOnCraft(rig, air, a) + together * share + alone * (one - share) -
                  V3<T>::of(o.pull) * taut[i] + V3<T>::of(o.pull.normalized()) * (against * num<T>(i % 2 == 0 ? 1 : -1)) + (shift.a + shift.ua[i] + drag_a) * m;
    // with a light load the plan itself asks for less upward than that
    force.z = most(force.z, num<T>(std::clamp(0.8 * (rig.m * (o.acc.z() + rig.g) - o.pull.z()), 2.0, k.up_least)));
    const T aside = root(force.x * force.x + force.y * force.y + num<T>(1e-9));
    const T less = least(one, num<T>(k.aside_most) * force.z / aside);
    force.x *= less, force.y *= less;
    const T     size = force.norm();
    const V3<T> want = force * (one / size), axis = a.u.cross(want);
    const T     cosine = a.u.dot(want);
    const V3<T> error = axis * root(num<T>(2) / most(one + cosine, num<T>(0.02)));
    const V3<T> spin = error * num<T>(k.tilt) + (V3<T>::of(o.rate) - a.w) * num<T>(k.tilt_rate) + V3<T>::of(o.spin_up);
    V3<T>       torque = spin * num<T>(rig.inertia) + a.u.cross(cables[i].pull) * l;
    torque -= a.u * torque.dot(a.u);
    const T big = torque.norm(), keep = least(one, num<T>(k.torque_most) / big);
    torque = torque * keep;
    const T room = big * keep * num<T>(1.2 / rig.place);
    c.force[i] = force;
    c.torque[i] = torque;
    c.thrust[i] = most(room, least(force.dot(a.u), num<T>(4 * rig.rotor_most) - room));
  }
  return c;
}

/// One step of the world under the commands. Velocities first: stable while the cables ring slower than 2 / dt.
template <class T>
void move(const Rig& rig, const Air& air, World<T>& s, const Command<T>& c, const std::array<Cable<T>, 4>& cables,
          const std::array<V3<T>, 4>& arms, double dt)
{
  const T     h = num<T>(dt), quick = num<T>(1 - std::exp(-dt / rig.lag)), one = num<T>(1);
  V3<T> on_load = airOn(air, s.v, air.drag_load) + V3<T>::of(air.load_push), turning = V3<T>::zero();
  for (int i = 0; i < 4; ++i) {
    Craft<T>&    a = s.a[i];
    const V3<T>& pull = cables[i].pull;
    on_load -= pull;
    turning -= arms[i].cross(pull);
    a.f += (c.thrust[i] - a.f) * quick;
    a.t += (c.torque[i] - a.t) * quick;
    const V3<T> force = a.u * a.f + pull + airOnCraft(rig, air, a) + V3<T>::of(air.push[i]);
    a.v += force * num<T>(dt / rig.m);
    a.v.z -= num<T>(dt * rig.g);
    a.p += a.v * h;
    const V3<T> torque = a.t - a.u.cross(pull) * num<T>(rig.lever);
    a.w += torque * num<T>(dt / rig.inertia);
    a.w -= a.u * a.w.dot(a.u);
    a.u += a.w.cross(a.u) * h;
    a.u = a.u * (one / a.u.norm());
  }
  s.v += on_load * num<T>(dt / air.load_mass);
  s.v.z -= num<T>(dt * rig.g);
  s.p += s.v * h;
  const V3<T> body = s.q.back(turning);
  const double jx = rig.load_inertia.x(), jy = rig.load_inertia.y(), jz = rig.load_inertia.z();
  const V3<T> w = s.w;
  s.w.x += (body.x - w.y * w.z * num<T>(jz - jy)) * num<T>(dt / jx);
  s.w.y += (body.y - w.z * w.x * num<T>(jx - jz)) * num<T>(dt / jy);
  s.w.z += (body.z - w.x * w.y * num<T>(jy - jx)) * num<T>(dt / jz);
  s.q = s.q.spun(s.w * num<T>(dt / 2));
}

template <class T>
struct Seen
{
  std::array<V3<T>, 4>    arms;
  std::array<Cable<T>, 4> cables;
};

template <class T>
Seen<T> look(const Rig& rig, const Air& air, const World<T>& s)
{
  Seen<T>     seen;
  const V3<T> w = s.q * s.w;
  for (int i = 0; i < 4; ++i) {
    seen.arms[i] = s.q * V3<T>::of(rig.hooks[i]);
    seen.cables[i] = cableOf(rig, air, s, i, seen.arms[i], w);
  }
  return seen;
}

}  // namespace slung_load::lab::ahead
