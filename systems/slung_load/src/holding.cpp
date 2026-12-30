#include "slung_load/holding.h"

#include "slung_load/hover_gain.h"

#include <Eigen/Cholesky>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace slung_load::whole {

namespace {

using Pulls = Eigen::Matrix<double, 3, 4>;
using Free = Eigen::Matrix<double, 6, 1>;
using Twelve = Eigen::Matrix<double, 12, 1>;

Eigen::Matrix3d cross(const Vec3& v)
{
  return (Eigen::Matrix3d() << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0).finished();
}

/// From a point, in the frame of a box, to its surface; below zero inside.
double toBox(const Vec3& point, const Vec3& half)
{
  const Vec3 out = point.cwiseAbs() - half;
  return out.cwiseMax(0.0).norm() + std::min(out.maxCoeff(), 0.0);
}

/// The pulls that carry the load, by their six free numbers, and by how much each condition is broken.
class Family
{
public:
  Family(const Vehicle& vehicle, const HoldAsk& ask, const HoldLimits& limits, const Push& air) : v_(vehicle), ask_(ask), limits_(limits)
  {
    Eigen::Matrix<double, 6, 12> all;
    for (int i = 0; i < 4; ++i) {
      all.block<3, 3>(0, 3 * i).setIdentity();
      all.block<3, 3>(3, 3 * i) = cross(ask.attitude * vehicle.load_hooks[i]);
    }
    Eigen::Matrix<double, 6, 1> need;
    need << Vec3(0, 0, vehicle.load_mass * vehicle.gravity) - air.force, -air.torque;
    const Eigen::JacobiSVD<Eigen::MatrixXd> svd(all, Eigen::ComputeFullU | Eigen::ComputeFullV);
    least_ = svd.solve(need);
    free_ = svd.matrixV().rightCols<6>();
  }

  Pulls pulls(const Free& z) const
  {
    const Twelve f = least_ + free_ * z;
    return Eigen::Map<const Pulls>(f.data());
  }
  Free nearest(const Pulls& pulls) const { return free_.transpose() * (Eigen::Map<const Twelve>(pulls.data()) - least_); }

  /// Each is zero when it is kept, and one when it is broken by about 1 N or 5 to 20 cm.
  Eigen::VectorXd broken(const Free& z) const
  {
    constexpr int                kPoints = 14;
    const Pulls                  f = this->pulls(z);
    const Vec3                   half = ask_.load_size / 2;
    const Eigen::Quaterniond     back = ask_.attitude.conjugate();
    const double                 span = v_.span(), body = span / 2;
    std::array<Vec3, 4>          hook, along, uav;
    Eigen::VectorXd              all(kCount);
    int                          n = 0;
    const auto                   keep = [&](double lack) { all[n++] = std::max(lack, 0.0); };
    const auto                   way = [&](int k) { return 0.1 + k * (v_.cable_length - 0.1) / (kPoints - 1); };
    for (int i = 0; i < 4; ++i) {
      const Vec3   pull = f.col(i), thrust = pull + Vec3(0, 0, v_.uav_mass * v_.gravity);
      const double tension = std::max(pull.norm(), 1e-9);
      along[i] = pull / tension, hook[i] = ask_.attitude * v_.load_hooks[i];
      uav[i] = hook[i] + (v_.cable_length + tension / kStiffness) * along[i] + v_.lever() * thrust.normalized();
      keep(limits_.tension_min - tension);
      keep((tension - limits_.tension_max) / 5);
      keep((thrust.norm() - limits_.thrust_max) / 5);
      keep((limits_.above - along[i].z()) * 5);
      double close = 0;
      for (int k = 0; k < kPoints; ++k) {
        close = std::max(close, std::min(limits_.clear + 0.03 * way(k), limits_.clear_most) - toBox(back * (hook[i] + way(k) * along[i]), half));
      }
      keep(20 * close);
      keep(5 * (body - toBox(back * uav[i], half)));
      keep(ask_.width > 0 ? 10 * (body + std::abs(ask_.position.y() + uav[i].y()) - ask_.width / 2) : 0.0);
      keep(ask_.reach > 0 ? 10 * (body + std::abs(uav[i].x()) - ask_.reach) : 0.0);
      for (int j = 0; j < i; ++j) {
        const Vec3 off = uav[i] - uav[j];
        keep(5 * (span + limits_.apart - off.norm()));
        keep(5 * (span - off.head<2>().norm()));
        double between = 1e9;
        for (int a = 0; a < kPoints; ++a) {
          for (int b = 0; b < kPoints; ++b) {
            between = std::min(between, (hook[i] + way(a) * along[i] - hook[j] - way(b) * along[j]).norm());
          }
        }
        keep(5 * (limits_.cables - between));
      }
    }
    return all;
  }

  /// Gauss and Newton, with a rein (Levenberg, Marquardt). @p to, if there is one, pulls it a little.
  Free kept(Free z, const std::optional<Free>& to) const
  {
    constexpr int    kSteps = 80;
    constexpr double kSlope = 1e-6;
    const double     pull = to ? 1e-3 : 1e-4;
    const Free       home = to.value_or(Free::Zero());
    double           rein = 1e-2;
    Eigen::VectorXd  now = this->broken(z);
    double           cost = now.squaredNorm() + pull * pull * (z - home).squaredNorm();
    for (int k = 0; k < kSteps && now.maxCoeff() > 0; ++k) {
      Eigen::MatrixXd slope(kCount, 6);
      for (int j = 0; j < 6; ++j) {
        slope.col(j) = (this->broken(z + kSlope * Free::Unit(j)) - now) / kSlope;
      }
      const Eigen::Matrix<double, 6, 6> curve = slope.transpose() * slope + pull * pull * Eigen::Matrix<double, 6, 6>::Identity();
      const Free                        down = slope.transpose() * now + pull * pull * (z - home);
      bool                              better = false;
      for (int tries = 0; tries < 8 && !better; ++tries) {
        Eigen::Matrix<double, 6, 6> held = curve;
        held.diagonal().array() += rein;
        const Free            next = z - held.ldlt().solve(down);
        const Eigen::VectorXd there = this->broken(next);
        const double          its = there.squaredNorm() + pull * pull * (next - home).squaredNorm();
        better = its < cost * (1 - 1e-10);
        rein = better ? std::max(rein / 5, 1e-8) : rein * 5;
        if (better) {
          z = next, now = there, cost = its;
        }
      }
      if (!better) {
        break;
      }
    }
    return z;
  }

private:
  static constexpr int kCount = 4 * 8 + 6 * 3;

  Vehicle                      v_;
  HoldAsk                      ask_;
  HoldLimits                   limits_;
  Twelve                       least_;
  Eigen::Matrix<double, 12, 6> free_;
};

constexpr double kBroken = 0.02;  // of what is one in Family::broken(): counts as kept

/// The jets press on the load, the load asks for other pulls, and with them the jets move: until both agree.
std::optional<Hold> settled(const Vehicle& vehicle, const HoldAsk& ask, const HoldLimits& limits, Pulls pulls, bool near)
{
  const int kRounds = ask.air ? 40 : 1;
  Push      air;
  if (near && ask.air) {
    air = ask.air(restingWith(vehicle, ask.position, ask.attitude, pulls).x);
  }
  for (int round = 0; round < kRounds; ++round) {
    const Family family(vehicle, ask, limits, air);
    const Free   from = family.nearest(pulls), z = family.kept(from, near || round > 0 ? std::optional(from) : std::nullopt);
    pulls = family.pulls(z);
    if (!pulls.allFinite() || (round == 0 && !near && family.broken(z).maxCoeff() > kBroken)) {
      return std::nullopt;
    }
    const Knot knot = restingWith(vehicle, ask.position, ask.attitude, pulls);
    const Push felt = ask.air ? ask.air(knot.x) : Push{};
    const double off = (felt.force - air.force).norm() + (felt.torque - air.torque).norm();
    if (off < 0.05) {
      return family.broken(z).maxCoeff() <= kBroken ? std::optional(Hold{knot, pulls, air}) : std::nullopt;
    }
    air.force += 0.5 * (felt.force - air.force), air.torque += 0.5 * (felt.torque - air.torque);
  }
  return std::nullopt;
}

}  // namespace

Knot restingWith(const Vehicle& vehicle, const Vec3& position, const Eigen::Quaterniond& attitude, const Pulls& pulls)
{
  Knot k;
  k.x.load = {position, Vec3::Zero(), attitude, Vec3::Zero()};
  for (int i = 0; i < 4; ++i) {
    const Vec3               pull = pulls.col(i), thrust = pull + Vec3(0, 0, vehicle.uav_mass * vehicle.gravity);
    const Eigen::Quaterniond turn = Eigen::Quaterniond::FromTwoVectors(Vec3::UnitZ(), thrust);
    const Vec3               hook = position + attitude * vehicle.load_hooks[i] + (vehicle.cable_length + pull.norm() / kStiffness) * pull.normalized();
    const Vec3               torque = vehicle.uav_hook.cross(turn.conjugate() * pull);  // the cable pulls the aircraft the other way
    k.x.uav[i] = {hook - turn * vehicle.uav_hook, Vec3::Zero(), turn, Vec3::Zero()};
    k.x.push[i] = {thrust.norm(), Vec3(torque.x(), torque.y(), 0)};
    k.u.segment<3>(3 * i) << thrust.norm(), torque.x(), torque.y();
  }
  return k;
}

std::optional<Hold> holdNear(const Vehicle& vehicle, const HoldAsk& ask, const Pulls& from, const HoldLimits& limits)
{
  return settled(vehicle, ask, limits, from, true);
}

std::vector<Hold> holds(const Vehicle& vehicle, const HoldAsk& ask, int starts, unsigned seed, const HoldLimits& limits)
{
  constexpr double  kSame = 1.5;  // N
  Random            random(seed);
  std::vector<Hold> all;
  for (int k = 0; k < starts; ++k) {
    Pulls        wild;
    const double size = std::array{5.0, 15.0, 30.0}[k % 3];
    for (int i = 0; i < 4; ++i) {
      wild.col(i) = size * random.normal3();
    }
    const auto found = settled(vehicle, ask, limits, wild, false);
    if (found && std::ranges::none_of(all, [&](const Hold& other) { return (other.pulls - found->pulls).cwiseAbs().maxCoeff() < kSame; })) {
      all.push_back(*found);
    }
  }
  return all;
}

Sway expectedSway(const Vehicle& vehicle, const Hold& hold, const Eigen::Matrix<double, kU, kX>& gain, const Eigen::Matrix<double, kU, kP>& feed,
                  const RoomAirConfig& config, double rotor_drag, double inflow)
{
  // errors, drafts (common, load, aircraft; each of a deviation of one), and what the law thinks that they push with
  constexpr int    kDrafts = 3 * 6, kForces = 3 * 5, kAll = kX + kDrafts + kForces;
  constexpr double kLate = 0.3;  // s
  using All = Eigen::MatrixXd;
  const World&  x = hold.knot.x;
  const Model   model(vehicle);
  const Slopes  s = slopes(model, hold.knot, {});
  RoomAirConfig calm = config;
  calm.draft = 0;
  const RoomAir room(vehicle, calm);
  AirScene      scene;
  const auto    moving = [](const Body& b) { return Moving{b.p, b.v, b.q, b.w}; };
  scene.load = moving(x.load);
  for (int i = 0; i < 4; ++i) {
    scene.uav[i] = moving(x.uav[i]), scene.thrust[i] = x.push[i].thrust;
  }
  // drafts -> forces on the load and on each aircraft, and the torque on the load
  Eigen::MatrixXd    force = Eigen::MatrixXd::Zero(kForces, kDrafts), torque = Eigen::MatrixXd::Zero(3, kDrafts);
  const double       size = config.draft / std::sqrt(3.0), shared = size * std::sqrt(config.common), own = size * std::sqrt(1 - config.common);
  constexpr double   kSmall = 0.05;  // m/s
  for (int j = 0; j < 3; ++j) {
    AirScene up = scene, down = scene;
    up.wind = kSmall * Vec3::Unit(j), down.wind = -up.wind;
    const Push a = room.onLoad(up), b = room.onLoad(down);
    const Vec3 f = (a.force - b.force) / (2 * kSmall), t = (a.torque - b.torque) / (2 * kSmall);
    force.col(j).head<3>() = shared * f, force.col(3 + j).head<3>() = own * f;
    torque.col(j) = shared * t, torque.col(3 + j) = own * t;
    for (int i = 0; i < 4; ++i) {
      const Vec3 axis = x.uav[i].q * Vec3::UnitZ(), e = Vec3::Unit(j), g = rotor_drag * (e - e.dot(axis) * axis) + 4 * inflow * e.dot(axis) * axis;
      force.col(j).segment<3>(3 + 3 * i) = shared * g, force.col(6 + 3 * i + j).segment<3>(3 + 3 * i) = own * g;
    }
  }
  const auto params = [](int f) { return f < 3 ? 4 + f : 12 + f - 3; };  // where Params keeps them
  Eigen::MatrixXd pushed(kX, kForces), fed(kU, kForces);
  for (int f = 0; f < kForces; ++f) {
    pushed.col(f) = s.d.col(params(f)), fed.col(f) = feed.col(params(f));
  }
  All a = All::Zero(kAll, kAll);
  a.topLeftCorner(kX, kX) = s.x - s.u * gain;
  a.block(0, kX, kX, kDrafts) = pushed * force;
  a.block(9, kX, 3, kDrafts) += kDesignStep * vehicle.load_inertia.cwiseInverse().asDiagonal() * (x.load.q.conjugate().toRotationMatrix() * torque);
  a.block(0, kX + kDrafts, kX, kForces) = -s.u * fed;
  const double keep = std::exp(-kDesignStep / config.draft_time), hear = kDesignStep / kLate;
  a.block(kX, kX, kDrafts, kDrafts).setIdentity();
  a.block(kX, kX, kDrafts, kDrafts) *= keep;
  a.block(kX + kDrafts, kX, kForces, kDrafts) = hear * force;
  a.bottomRightCorner(kForces, kForces) = (1 - hear) * All::Identity(kForces, kForces);
  All p = All::Zero(kAll, kAll);
  p.block(kX, kX, kDrafts, kDrafts).diagonal().setConstant(1 - keep * keep);
  for (int k = 0; k < 40; ++k) {  // the sum of all that has come in, twice as long each time
    const All more = a * p * a.transpose();
    p += more;
    a = (a * a).eval();
    if (more.norm() < 1e-9 * p.norm()) {
      break;
    }
  }
  Sway sway{};
  for (int c = 0; c < 8; ++c) {
    const Vec3 at = 0.5 * Vec3(c & 1 ? 1 : -1, c & 2 ? 1 : -1, c & 4 ? 1 : -1).cwiseProduct(config.load_size);
    Eigen::Matrix<double, 1, kLoad> row = Eigen::Matrix<double, 1, kLoad>::Zero();
    row[1] = 1;
    row.segment<3>(6) = -(x.load.q.toRotationMatrix() * cross(at)).row(1);
    sway.corner = std::max(sway.corner, std::sqrt(row.dot(row * p.topLeftCorner(kLoad, kLoad))));
  }
  for (int i = 0; i < 4; ++i) {
    sway.aircraft[i] = std::sqrt(p(uavAt(i) + 1, uavAt(i) + 1));
  }
  return sway;
}

}  // namespace slung_load::whole
