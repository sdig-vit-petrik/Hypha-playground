#include "slung_load/plant.h"

#include "slung_load/trajectory.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace slung_load {

Plant::Plant(const Vehicle& vehicle, const std::string& model_file, const Effects& effects, std::unique_ptr<Air> air)
  : vehicle_(vehicle), effects_(effects), random_(effects.seed),
    air_(air ? std::move(air) : std::make_unique<PointAir>(vehicle, effects.harsh.jets)), stiffness_(vehicle.cable_stiffness), load_mass_(vehicle.load_mass)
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
  stiffness_ *= effects.harsh.stiffer;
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
  spec->option.timestep = kStep / effects.harsh.substeps;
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
  return {direction, direction.cross(speed) / length, this->whole(i) && stretch > 0 ? std::max(0.0, pull) : 0.0};
}

void Plant::reset(const State& nominal)
{
  State formation = nominal;
  for (int i = 0; i < kUavs; ++i) {
    formation[at::tension(i)] *= load_mass_ / vehicle_.load_mass;
  }
  underway_.clear();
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
    const Eigen::Quaterniond turn = Eigen::Quaterniond::FromTwoVectors(Vec3::UnitZ(), up);
    const Vec3 aside = turn * Vec3(vehicle_.uav_hook.x(), vehicle_.uav_hook.y(), 0.0);  // of the hook from the aircraft's z
    place(i + 1, hook.position - longer + vehicle_.lever() * up - aside, turn, hook.velocity, Vec3::Zero());
  }
  for (int i = 0; i <= kUavs; ++i) {  // at rest
    specific_force_[i] = body(i).attitude.conjugate() * Vec3(0, 0, vehicle_.gravity);
  }
  mj_forward(model_.get(), data_.get());
}

AirScene Plant::scene() const
{
  const auto moving = [this](int index) {
    const Body b = body(index);
    return Moving{b.position, b.velocity, b.attitude, b.rate};
  };
  AirScene scene{.load = moving(0), .wind = wind_};
  for (int i = 0; i < kUavs; ++i) {
    scene.uav[i] = moving(i + 1);
    for (const double speed : speeds_[i]) {
      scene.thrust[i] += vehicle_.thrustOf(speed);
    }
  }
  return scene;
}

void Plant::step(const std::array<Rotors, kUavs>& commands)
{
  const Harsh& harsh = effects_.harsh;
  underway_.push_back(commands);
  while (std::ssize(underway_) > harsh.late + 1) {
    underway_.pop_front();
  }
  std::array<Rotors, kUavs> thrusts = underway_.front();
  if (effects_.dead && time() >= effects_.dead->from - 1e-9) {
    thrusts[effects_.dead->aircraft].fill(0.0);
  }
  if (effects_.wind) {
    const double keep = std::exp(-kStep / effects_.wind_time);
    gust_ = keep * gust_ + effects_.wind_turbulence * std::sqrt(1.0 - keep * keep) * random_.normal3();
  }
  const double now = time(), hover = vehicle_.speedOf(vehicle_.uav_mass * vehicle_.gravity / 4);
  ++steps_;
  wind_ = wind_mean_ + gust_ + (lasts(effects_.gust, now) ? effects_.gust->what : Vec3(Vec3::Zero()));
  air_->step(kStep);
  for (int part_of_step = 0; part_of_step < harsh.substeps; ++part_of_step) {
    mju_zero(data_->xfrc_applied, 6 * model_->nbody);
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
    AirScene   around = this->scene();
    if (effects_.drag) {
      const Push push = air_->onLoad(around);
      apply(0, load, push.force, push.torque);
    }
    if (lasts(effects_.push, now)) {
      apply(0, load, effects_.push->what, Vec3::Zero());
    }
    for (int i = 0; i < kUavs; ++i) {
      const Body uav = body(i + 1);
      const Vec3 blows = air_->flowAt(around, i), up = uav.attitude * Vec3::UnitZ(), against = blows - uav.velocity;
      Rotors     given;
      for (size_t r = 0; r < 4; ++r) {
        const double wanted = vehicle_.speedOf(thrusts[i][r]);
        const double lag = harsh.spin_down > 0 && wanted < speeds_[i][r] ? harsh.spin_down : vehicle_.rotor_lag;
        speeds_[i][r] = effects_.rotor_lag ? wanted + (speeds_[i][r] - wanted) * std::exp(-kStep / harsh.substeps / lag) : wanted;
        given[r] = thrust_factor_[i] * (effects_.rotor_lag ? vehicle_.thrustOf(speeds_[i][r]) : thrusts[i][r]);
        if (harsh.inflow > 0) {
          given[r] = std::max(0.0, given[r] + harsh.inflow * speeds_[i][r] / hover * against.dot(up));
        }
      }
      if (effects_.drag) {
        apply(i + 1, uav, vehicle_.drag(vehicle_.uav_area, uav.velocity, blows) + harsh.rotor_drag * (against - against.dot(up) * up), Vec3::Zero());
        const Push push = air_->onAircraft(around, i);
        apply(i + 1, uav, push.force, push.torque);
      }
      // the jets of the next one feel what these rotors have just come to
      around.thrust[i] = 0;
      for (const double speed : speeds_[i]) {
        around.thrust[i] += vehicle_.thrustOf(speed);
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
      if (harsh.cable_area > 0) {
        const Vec3 past = wind_ - (uav.velocity + load.velocity) / 2, across = past - past.dot(line.direction) * line.direction;
        const Vec3 half = 0.25 * vehicle_.air_density * harsh.cable_area * across.norm() * across;
        apply(i + 1, uav, half, (uav.attitude * vehicle_.uav_hook).cross(half));
        apply(0, load, half, (load.attitude * vehicle_.load_hooks[i]).cross(half));
      }
    }
    specific_force_[0] = load.attitude.conjugate() * force_on[0] / load_mass_;
    for (int i = 1; i <= kUavs; ++i) {
      specific_force_[i] = body(i).attitude.conjugate() * force_on[i] / vehicle_.uav_mass;
    }
    mj_step(model_.get(), data_.get());
  }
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

bool Plant::whole(int i) const
{
  return !effects_.cut || effects_.cut->aircraft != i || time() < effects_.cut->from - 1e-9;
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
