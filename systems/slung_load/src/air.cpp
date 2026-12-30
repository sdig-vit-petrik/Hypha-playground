#include "slung_load/air.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace slung_load {

Vec3 jetAt(const Vehicle& vehicle, const AirScene& scene, const Vec3& at, int from)
{
  constexpr double kDecay = 10.11, kSpread = 0.07668, kOrigin = 5.817, kMerged = 2.5;
  const Moving&    other = scene.uav[from];
  const Vec3       up = other.attitude * Vec3::UnitZ(), off = at - other.position;
  const double     below = -off.dot(up), aside = (off + below * up).norm();
  if (below < 0.1) {
    return Vec3::Zero();
  }
  const double length = 2 * vehicle.arm, far = std::max(below / length, kMerged) + kOrigin;
  const double induced = std::sqrt(scene.thrust[from] / (2 * vehicle.air_density * vehicle.discArea()));
  const double out = aside / (length * kSpread * far), profile = 1 + (std::numbers::sqrt2 - 1) * out * out;
  return -induced * kDecay / far / (profile * profile) * up;
}

Vec3 jetsAt(const Vehicle& vehicle, const AirScene& scene, const Vec3& at, int but)
{
  Vec3 all = Vec3::Zero();
  for (int j = 0; j < kUavs; ++j) {
    if (j != but) {
      all += jetAt(vehicle, scene, at, j);
    }
  }
  return all;
}

Vec3 PointAir::at(const AirScene& scene, const Vec3& place, int but) const
{
  return jets_ > 0 ? Vec3(scene.wind + jets_ * jetsAt(vehicle_, scene, place, but)) : scene.wind;
}

Push PointAir::onLoad(const AirScene& scene) const
{
  return {vehicle_.drag(vehicle_.load_area, scene.load.velocity, this->at(scene, scene.load.position, -1)), Vec3::Zero()};
}

Vec3 PointAir::flowAt(const AirScene& scene, int uav) const
{
  return this->at(scene, scene.uav[uav].position, uav);
}

const Registry<FaceLaw>& faceLaws()
{
  struct WholeWind : FaceLaw
  {
    double square(const Vec3& wind, double into) const override
    {
      return wind.norm() * into;
    }
  };
  struct NormalWind : FaceLaw
  {
    double square(const Vec3& /*wind*/, double into) const override
    {
      return into * into;
    }
  };
  static const Registry<FaceLaw> all = Registry<FaceLaw>("face law")
                                         .add("whole_wind", [] { return std::make_unique<WholeWind>(); })
                                         .add("normal_wind", [] { return std::make_unique<NormalWind>(); });
  return all;
}

RoomAir::RoomAir(const Vehicle& vehicle, const RoomAirConfig& config)
  : vehicle_(vehicle), config_(config), law_(faceLaws().make(config.face_law)), random_(config.seed)
{
  if (!(config.load_size.minCoeff() > 0)) {
    throw std::invalid_argument("RoomAir: the load has no size");
  }
  if (!(config.common >= 0 && config.common <= 1)) {
    throw std::invalid_argument("RoomAir: common is a part, between 0 and 1");
  }
  constexpr double kPatch = 0.25;  // m, at most: a jet is some 0.3 m wide where it meets the load
  const Vec3       half = config.load_size / 2;
  for (int axis = 0; axis < 3; ++axis) {
    const int u = (axis + 1) % 3, w = (axis + 2) % 3;
    const int nu = static_cast<int>(std::ceil(config.load_size[u] / kPatch)), nw = static_cast<int>(std::ceil(config.load_size[w] / kPatch));
    for (const double side : {-1.0, 1.0}) {
      for (int i = 0; i < nu; ++i) {
        for (int j = 0; j < nw; ++j) {
          Patch patch{Vec3::Zero(), side * Vec3::Unit(axis), config.load_size[u] * config.load_size[w] / (nu * nw)};
          patch.at[axis] = side * half[axis];
          patch.at[u] = half[u] * ((2 * i + 1.0) / nu - 1);
          patch.at[w] = half[w] * ((2 * j + 1.0) / nw - 1);
          patches_.push_back(patch);
        }
      }
    }
  }
  std::ranges::generate(drafts_, [&] { return random_.normal3(); });
  std::ranges::generate(shakes_, [&] { return random_.normal3(); });
}

void RoomAir::step(double dt)
{
  const auto on = [&](auto& all, double time) {
    const double keep = std::exp(-dt / time), fresh = std::sqrt(1 - keep * keep);
    for (Vec3& each : all) {
      each = keep * each + fresh * random_.normal3();
    }
  };
  on(drafts_, config_.draft_time), on(shakes_, config_.turbulence_time);
}

Vec3 RoomAir::jets(const AirScene& scene, const Vec3& at, int body) const
{
  Vec3 all = Vec3::Zero();
  for (int j = 0; j < kUavs; ++j) {
    if (j != body) {
      const Vec3 mean = config_.jets * jetAt(vehicle_, scene, at, j);
      all += mean + config_.turbulence * mean.norm() * shakes_[j];
    }
  }
  return all;
}

Vec3 RoomAir::draft(int body) const
{
  return config_.draft / std::numbers::sqrt3 * (std::sqrt(config_.common) * drafts_[0] + std::sqrt(1 - config_.common) * drafts_[body + 2]);
}

Push RoomAir::onLoad(const AirScene& scene) const
{
  const Moving& load = scene.load;
  const Vec3    spin = load.attitude * load.rate, everywhere = scene.wind + this->draft(-1) - load.velocity;
  Push          sum;
  for (const Patch& patch : patches_) {
    const Vec3   lever = load.attitude * patch.at, normal = load.attitude * patch.normal;
    const Vec3   wind = everywhere - spin.cross(lever) + this->jets(scene, load.position + lever, -1);
    const double into = -wind.dot(normal);
    if (into <= 0) {  // the lee: its suction is part of the coefficient of the other side
      continue;
    }
    const Vec3 force = -0.5 * vehicle_.air_density * config_.drag * patch.area * law_->square(wind, into) * normal;
    sum.force += force;
    sum.torque += lever.cross(force);
  }
  return sum;
}

Vec3 RoomAir::flowAt(const AirScene& scene, int uav) const
{
  return scene.wind + this->draft(uav) + this->jets(scene, scene.uav[uav].position, uav);
}

Push RoomAir::onAircraft(const AirScene& scene, int uav) const
{
  if (config_.width <= 0) {
    return {};
  }
  const double most = config_.wall_pull * vehicle_.uav_mass * vehicle_.gravity;
  const auto   draw = [&](double gap) {
    const double near = std::clamp(1 - gap / config_.wall_reach, 0.0, 1.0);
    return most * near * near;
  };
  const double y = scene.uav[uav].position.y(), room = (config_.width - vehicle_.span()) / 2;
  return {Vec3(0, draw(room - y) - draw(room + y), 0), Vec3::Zero()};
}

}  // namespace slung_load
