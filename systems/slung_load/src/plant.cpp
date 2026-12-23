#include "slung_load/plant.h"

#include "slung_load/trajectory.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace slung_load {

Plant::Plant(const Vehicle& vehicle, const std::string& model_file, const Effects& effects)
  : vehicle_(vehicle), effects_(effects), random_(effects.seed), stiffness_(vehicle.cable_stiffness), load_mass_(vehicle.load_mass)
{
  lengths_.fill(vehicle.cable_length);
  thrust_factor_.fill(1.0);
  specific_force_.fill(Vec3::Zero());
  if (effects.mismatch) {
    const auto off = [&](double most) { return random_.uniform(-most, most); };
    stiffness_ *= random_.uniform(1.0, effects.stiffness_most);
    load_mass_ *= 1.0 + off(effects.mass_off);
    std::ranges::for_each(lengths_, [&](double& length) { length += off(effects.length_off); });
    std::ranges::for_each(thrust_factor_, [&](double& factor) { factor += off(effects.thrust_off); });
  }
  if (effects.wind) {
    const double from = random_.uniform(0.0, 2.0 * std::numbers::pi);
    wind_mean_ = effects.wind_mean * Vec3(std::cos(from), std::sin(from), 0.0);
    gust_ = effects.wind_turbulence * random_.normal3();
    wind_ = wind_mean_ + gust_;
  }

  char                                              error[1000] = "";
  const std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
    mj_parseXML(model_file.c_str(), nullptr, error, sizeof error), mj_deleteSpec);
  if (!spec) {
    throw std::runtime_error("cannot load '" + model_file + "': " + error);
  }
  spec->option.timestep = kStep;
  spec->option.gravity[2] = -vehicle.gravity;
  const std::array<std::string, kUavs + 1> names{"load", "uav1", "uav2", "uav3", "uav4"};
  for (const std::string& name : names) {
    mjsBody* body = mjs_findBody(spec.get(), name.c_str());
    if (body == nullptr) {
      throw std::runtime_error("'" + model_file + "' has no body '" + name + "'");
    }
    const bool  load = name == "load";
    const Vec3& inertia = load ? vehicle.load_inertia : vehicle.uav_inertia;
    body->mass = load ? load_mass_ : vehicle.uav_mass;
    std::copy_n(inertia.data(), 3, body->inertia);
    body->explicitinertial = 1;
  }
  model_.reset(mj_compile(spec.get(), nullptr));
  if (!model_) {
    throw std::runtime_error("cannot compile '" + model_file + "': " + mjs_getError(spec.get()));
  }
  data_.reset(mj_makeData(model_.get()));
  for (size_t b = 0; b < names.size(); ++b) {
    ids_[b] = mj_name2id(model_.get(), mjOBJ_BODY, names[b].c_str());
    if (model_->body_dofnum[ids_[b]] != 6) {
      throw std::runtime_error("the body '" + names[b] + "' of '" + model_file + "' is not free");
    }
  }
}

Plant::Body Plant::body(int index) const
{
  const int     id = ids_[index], dof = model_->body_dofadr[id], qpos = model_->jnt_qposadr[model_->body_jntadr[id]];
  const double* q = data_->qpos + qpos;
  const double* v = data_->qvel + dof;
  return {id, qpos, dof, Vec3(q[0], q[1], q[2]), Vec3(v[0], v[1], v[2]), Vec3(v[3], v[4], v[5]),
          Eigen::Quaterniond(q[3], q[4], q[5], q[6])};
}

Plant::Cable Plant::cable(int i) const
{
  const Body   load = body(0), uav = body(i + 1);
  const Vec3   lever = load.attitude * vehicle_.load_hooks[i], hook = uav.attitude * vehicle_.uav_hook;
  const Vec3   along = load.position + lever - uav.position - hook;
  const Vec3   speed = load.velocity + (load.attitude * load.rate).cross(lever) - uav.velocity -
                     (uav.attitude * uav.rate).cross(hook);
  const double length = along.norm(), stretch = length - lengths_[i];
  const Vec3   direction = along / length;
  const double pull = stiffness_ * stretch + vehicle_.cable_damping * speed.dot(direction);
  return {direction, direction.cross(speed) / length, stretch > 0 ? std::max(0.0, pull) : 0.0};
}

void Plant::reset(const State& nominal)
{
  State formation = nominal;
  for (int i = 0; i < kUavs; ++i) {
    formation[at::tension(i)] *= load_mass_ / vehicle_.load_mass;
  }
  mj_resetData(model_.get(), data_.get());
  const auto place = [&](int index, const Vec3& position, const Eigen::Quaterniond& turn, const Vec3& velocity, const Vec3& rate) {
    const Body b = body(index);
    double*    q = data_->qpos + b.qpos;
    double*    v = data_->qvel + b.dof;
    for (int k = 0; k < 3; ++k) {
      q[k] = position[k];
      v[k] = velocity[k];
      v[3 + k] = rate[k];
    }
    q[3] = turn.w();
    q[4] = turn.x();
    q[5] = turn.y();
    q[6] = turn.z();
  };
  place(0, part(formation, at::position), attitude(formation), part(formation, at::velocity), part(formation, at::body_rate));
  for (int i = 0; i < kUavs; ++i) {
    const auto hook = hookOf(vehicle_, formation, i, {load_mass_});
    const Vec3 thrust = Vec3(0, 0, vehicle_.uav_mass * vehicle_.gravity) - hook.pull, up = thrust.normalized();
    const Vec3 longer = (lengths_[i] - vehicle_.cable_length + hook.pull.norm() / stiffness_) * hook.pull.normalized();
    speeds_[i].fill(vehicle_.speedOf(thrust.norm() / 4 / thrust_factor_[i]));
    place(i + 1, hook.position - longer + vehicle_.lever() * up,
          Eigen::Quaterniond::FromTwoVectors(Vec3::UnitZ(), up), hook.velocity, Vec3::Zero());
  }
  for (int i = 0; i <= kUavs; ++i) {  // at rest
    specific_force_[i] = body(i).attitude.conjugate() * Vec3(0, 0, vehicle_.gravity);
  }
  mj_forward(model_.get(), data_.get());
}

Vec3 Plant::air(const Vec3& place, int i) const
{
  Vec3 all = wind_;
  for (int j = 0; effects_.wake > 0 && j < kUavs; ++j) {
    if (j == i) {
      continue;
    }
    const Body   uav = body(j + 1);
    const Vec3   down = uav.attitude * -Vec3::UnitZ(), to = place - uav.position;
    const double size = 2 * vehicle_.arm, s = to.dot(down) / size;
    if (s <= 0) {
      continue;
    }
    double thrust = 0;
    for (double speed : speeds_[j]) {
      thrust += vehicle_.thrustOf(speed);
    }
    // Bauersfeld et al. 2024, eq. 1, 3, 5, 6 and 9; nearer than 2.5 sizes the four jets are not one yet, and it is held
    const double at_rotors = std::sqrt(thrust / (8 * vehicle_.air_density * std::numbers::pi * vehicle_.rotor_radius * vehicle_.rotor_radius));
    const double far = std::max(s, 2.5) + 5.817;
    const double xi = (to - s * size * down).norm() / (0.07668 * far * size);
    all += effects_.wake * at_rotors * 10.11 / far / std::pow(1 + (std::numbers::sqrt2 - 1) * xi * xi, 2) * down;
  }
  return all;
}

void Plant::step(const std::array<Rotors, kUavs>& thrusts)
{
  mju_zero(data_->xfrc_applied, 6 * model_->nbody);
  if (effects_.wind) {
    const double keep = std::exp(-kStep / effects_.wind_time);
    gust_ = keep * gust_ + effects_.wind_turbulence * std::sqrt(1.0 - keep * keep) * random_.normal3();
  }
  const double now = time();
  ++steps_;
  wind_ = wind_mean_ + gust_ + (lasts(effects_.gust, now) ? effects_.gust->what : Vec3(Vec3::Zero()));
  std::array<Vec3, kUavs + 1> force_on;
  const auto apply = [&](int index, const Body& b, const Vec3& force, const Vec3& torque) {  // world, at the centre of mass
    force_on[index] += force;
    for (int k = 0; k < 3; ++k) {
      data_->xfrc_applied[6 * b.id + k] += force[k];
      data_->xfrc_applied[6 * b.id + 3 + k] += torque[k];
    }
  };
  force_on.fill(Vec3::Zero());
  const Body load = body(0);
  if (effects_.drag) {
    apply(0, load, vehicle_.drag(vehicle_.load_area, load.velocity, air(load.position, -1)), Vec3::Zero());
  }
  if (lasts(effects_.push, now)) {
    apply(0, load, effects_.push->what, Vec3::Zero());
  }
  for (int i = 0; i < kUavs; ++i) {
    const Body uav = body(i + 1);
    Rotors     given;
    for (size_t r = 0; r < 4; ++r) {
      const double wanted = vehicle_.speedOf(thrusts[i][r]);
      speeds_[i][r] = effects_.rotor_lag ? wanted + (speeds_[i][r] - wanted) * std::exp(-kStep / vehicle_.rotor_lag) : wanted;
      given[r] = thrust_factor_[i] * (effects_.rotor_lag ? vehicle_.thrustOf(speeds_[i][r]) : thrusts[i][r]);
      if (effects_.inflow > 0) {
        constexpr double kX[4] = {1, -1, -1, 1}, kY[4] = {1, 1, -1, -1};
        const double     a = vehicle_.arm / std::numbers::sqrt2;
        const Vec3       lever = uav.attitude * Vec3(a * kX[r], a * kY[r], 0), axis = uav.attitude * Vec3::UnitZ();
        const Vec3       moves = uav.velocity + (uav.attitude * uav.rate).cross(lever);
        given[r] *= vehicle_.keeps(speeds_[i][r], effects_.inflow * (moves - air(uav.position + lever, i)).dot(axis));
      }
    }
    if (effects_.drag) {
      apply(i + 1, uav, vehicle_.drag(vehicle_.uav_area, uav.velocity, air(uav.position, i)), Vec3::Zero());
    }
    if (i == 0 && lasts(effects_.knock, now)) {
      apply(i + 1, uav, effects_.knock->what, Vec3::Zero());
    }
    const Cable           line = cable(i);
    const Vec3            pull = line.tension * line.direction;
    const Eigen::Vector4d rotors = wrench(vehicle_, given);
    apply(i + 1, uav, uav.attitude * Vec3(0, 0, rotors[0]) + pull,
          uav.attitude * Vec3(rotors.tail<3>()) + (uav.attitude * vehicle_.uav_hook).cross(pull));
    apply(0, load, -pull, -(load.attitude * vehicle_.load_hooks[i]).cross(pull));
  }
  specific_force_[0] = load.attitude.conjugate() * force_on[0] / load_mass_;
  for (int i = 1; i <= kUavs; ++i) {
    specific_force_[i] = body(i).attitude.conjugate() * force_on[i] / vehicle_.uav_mass;
  }
  mj_step(model_.get(), data_.get());
}

double Plant::time() const
{
  return static_cast<double>(steps_) * kStep;
}

State Plant::formation() const
{
  State      x = State::Zero();
  const Body load = body(0);
  x.segment<3>(at::position) = load.position;
  x.segment<4>(at::attitude) << load.attitude.w(), load.attitude.vec();
  x.segment<3>(at::velocity) = load.velocity;
  x.segment<3>(at::body_rate) = load.rate;
  for (int i = 0; i < kUavs; ++i) {
    const Cable line = cable(i);
    x.segment<3>(at::cable(i)) = line.direction;
    x.segment<3>(at::cable_rate(i)) = line.rate;
    x[at::tension(i)] = line.tension;
  }
  return x;
}

UavState Plant::uav(int i) const
{
  const Body b = body(i + 1);
  return {b.position, b.velocity, b.attitude, b.rate};
}

double Plant::tension(int i) const
{
  return cable(i).tension;
}

double Plant::length(int i) const
{
  const Body load = body(0), uav = body(i + 1);
  return (load.position + load.attitude * vehicle_.load_hooks[i] - uav.position - uav.attitude * vehicle_.uav_hook).norm();
}

Rotors Plant::rotorSpeeds(int i) const
{
  return speeds_[i];
}

Vec3 Plant::specificForce(int body) const
{
  return specific_force_[body];
}

}  // namespace slung_load
