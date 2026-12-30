#include "slung_load/whole_model.h"

#include <algorithm>
#include <cmath>

namespace slung_load::whole {

Params vectorOf(const Unknown& d)
{
  Params v;
  v << d.mass, d.wind, d.force, d.soft, d.longer[0], d.longer[1], d.longer[2], d.longer[3], d.shove[0], d.shove[1], d.shove[2], d.shove[3];
  return v;
}

Unknown unknownOf(const Params& v)
{
  return {v[0], v.segment<3>(1), v.segment<3>(4), v[7], {v[8], v[9], v[10], v[11]},
          {v.segment<3>(12), v.segment<3>(15), v.segment<3>(18), v.segment<3>(21)}};
}

Pull Model::pull(const Body& load, const Body& uav, int i, const Unknown& d, bool slack) const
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

Model::Rates Model::rates(const World& x, const Commands& command, const Unknown& d, bool slack) const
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

World Model::along(const World& x, const Rates& r, double dt)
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

World Model::step(const World& x, const Commands& u, const Unknown& d, double dt, int count, bool slack) const
{
  World y = x;
  for (int k = 0; k < count; ++k) {
    const double h = dt / count;
    y = along(y, rates(along(y, rates(y, u, d, slack), h / 2), u, d, slack), h);
  }
  return y;
}

Tilt tiltOf(const Eigen::Quaterniond& q, const Eigen::Quaterniond& reference)
{
  const Eigen::Quaterniond e = reference.conjugate() * q;
  const double             n = std::hypot(e.w(), e.z());
  const Eigen::Quaterniond heading = n > 1e-6 ? Eigen::Quaterniond(e.w() / n, 0, 0, e.z() / n) : Eigen::Quaterniond::Identity();
  return {heading, rotationVector(e * heading.conjugate())};
}

Error errorOf(const World& x, const World& r)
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

World moved(const World& r, const Error& e)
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

}  // namespace slung_load::whole
