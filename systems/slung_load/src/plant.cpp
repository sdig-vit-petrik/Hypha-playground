#include "slung_load/plant.h"

#include "slung_load/trajectory.h"

#include <algorithm>
#include <stdexcept>

namespace slung_load {

Plant::Plant(const Vehicle& vehicle, const std::string& model_file) : vehicle_(vehicle)
{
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
    body->mass = load ? vehicle.load_mass : vehicle.uav_mass;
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
  const double length = along.norm(), stretch = length - vehicle_.cable_length;
  const Vec3   direction = along / length;
  const double pull = vehicle_.cable_stiffness * stretch + vehicle_.cable_damping * speed.dot(direction);
  return {direction, direction.cross(speed) / length, stretch > 0 ? std::max(0.0, pull) : 0.0};
}

void Plant::reset(const State& formation)
{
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
    const auto hook = hookOf(vehicle_, formation, i);
    const Vec3 up = (Vec3(0, 0, vehicle_.uav_mass * vehicle_.gravity) - hook.pull).normalized();
    place(i + 1, hook.position - hook.pull / vehicle_.cable_stiffness + vehicle_.lever() * up,
          Eigen::Quaterniond::FromTwoVectors(Vec3::UnitZ(), up), hook.velocity, Vec3::Zero());
  }
  mj_forward(model_.get(), data_.get());
}

void Plant::step(const std::array<Rotors, kUavs>& thrusts)
{
  mju_zero(data_->xfrc_applied, 6 * model_->nbody);
  const auto apply = [&](const Body& b, const Vec3& force, const Vec3& torque) {  // world, at the centre of mass
    for (int k = 0; k < 3; ++k) {
      data_->xfrc_applied[6 * b.id + k] += force[k];
      data_->xfrc_applied[6 * b.id + 3 + k] += torque[k];
    }
  };
  const Body load = body(0);
  for (int i = 0; i < kUavs; ++i) {
    const Body            uav = body(i + 1);
    const Cable           line = cable(i);
    const Vec3            pull = line.tension * line.direction;
    const Eigen::Vector4d rotors = wrench(vehicle_, thrusts[i]);
    apply(uav, uav.attitude * Vec3(0, 0, rotors[0]) + pull,
          uav.attitude * Vec3(rotors.tail<3>()) + (uav.attitude * vehicle_.uav_hook).cross(pull));
    apply(load, -pull, -(load.attitude * vehicle_.load_hooks[i]).cross(pull));
  }
  mj_step(model_.get(), data_.get());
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

}  // namespace slung_load
