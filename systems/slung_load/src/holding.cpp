#include "slung_load/holding.h"

#include "slung_load/hover_gain.h"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string_view>

namespace slung_load::whole {

namespace {

using Pulls = Eigen::Matrix<double, 3, 4>;
using Free = Eigen::Matrix<double, 6, 1>;
using Twelve = Eigen::Matrix<double, 12, 1>;

Eigen::Matrix3d cross(const Vec3& v)
{
  return (Eigen::Matrix3d() << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0).finished();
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
        close = std::max(close, std::min(limits_.clear + 0.03 * way(k), limits_.clear_most) - ask_.shape.near(back * (hook[i] + way(k) * along[i]), limits_.clear_most));
      }
      keep(20 * close);
      keep(5 * (body - ask_.shape.near(back * uav[i], body)));
      keep(ask_.room ? 10 * (body + ask_.keep - ask_.room->gap(ask_.position + uav[i])) : 0.0);
      keep(ask_.room ? 10 * (kCable - ask_.room->gap(ask_.position + hook[i] + v_.cable_length / 2 * along[i])) : 0.0);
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
  static constexpr int    kCount = 4 * 9 + 6 * 3;
  static constexpr double kCable = 0.03;  // m, from its middle to a wall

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

Hold restingNear(const Vehicle& vehicle, const HoldAsk& ask, const Pulls& pulls)
{
  Hold hold{restingWith(vehicle, ask.position, ask.attitude, pulls), pulls, {}};
  for (int k = 0; k < (ask.air ? 6 : 1); ++k) {
    hold.air = ask.air ? ask.air(hold.knot.x) : Push{};
    const Family family(vehicle, ask, {}, hold.air);
    hold.pulls = family.pulls(family.nearest(hold.pulls));
    hold.knot = restingWith(vehicle, ask.position, ask.attitude, hold.pulls);
  }
  return hold;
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
  // errors, drafts (common, load, aircraft) and the shakes of the jets, each of a deviation of one, and what the law thinks that they push with
  constexpr int    kSlow = 3 * 6, kDrafts = kSlow + 3 * 4, kForces = 3 * 5, kAll = kX + kDrafts + kForces;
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
  // A face feels the square of what blows into it, and nothing of a small wind along it. Asked for at this many deviations, a square has the RMS that it has, and what is in
  // proportion stays as it is
  constexpr double kPart = std::numbers::sqrt3;
  const double     small = std::max(kPart * size, 0.05);  // m/s
  for (int j = 0; j < 3; ++j) {
    AirScene up = scene, down = scene;
    up.wind = small * Vec3::Unit(j), down.wind = -up.wind;
    const Push a = room.onLoad(up), b = room.onLoad(down);
    const Vec3 f = (a.force - b.force) / (2 * small), t = (a.torque - b.torque) / (2 * small);
    force.col(j).head<3>() = shared * f, force.col(3 + j).head<3>() = own * f;
    torque.col(j) = shared * t, torque.col(3 + j) = own * t;
    for (int i = 0; i < 4; ++i) {
      const Vec3 axis = x.uav[i].q * Vec3::UnitZ(), e = Vec3::Unit(j), g = rotor_drag * (e - e.dot(axis) * axis) + 4 * inflow * e.dot(axis) * axis;
      force.col(j).segment<3>(3 + 3 * i) = shared * g, force.col(6 + 3 * i + j).segment<3>(3 + 3 * i) = own * g;
    }
  }
  // the jets, as they shake: on the load by what its faces say, on an aircraft by what it says of a flow
  const RoomAir::Shakes calm_jets{Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};
  for (int jet = 0; config.turbulence > 0 && jet < 4; ++jet) {
    for (int j = 0; j < 3; ++j) {
      RoomAir::Shakes up = calm_jets, down = calm_jets;
      up[jet] = kPart * Vec3::Unit(j), down[jet] = -up[jet];
      const Push a = room.onLoad(scene, up), b = room.onLoad(scene, down);
      const int  col = kSlow + 3 * jet + j;
      force.col(col).head<3>() = (a.force - b.force) / (2 * kPart), torque.col(col) = (a.torque - b.torque) / (2 * kPart);
      for (int i = 0; i < 4; ++i) {
        const Vec3 axis = x.uav[i].q * Vec3::UnitZ(), flow = (room.flowAt(scene, i, up) - room.flowAt(scene, i, down)) / (2 * kPart);
        force.col(col).segment<3>(3 + 3 * i) = rotor_drag * (flow - flow.dot(axis) * axis) + 4 * inflow * flow.dot(axis) * axis;
      }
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
  const double    hear = kDesignStep / kLate;
  Eigen::VectorXd keep(kDrafts);
  keep << Eigen::VectorXd::Constant(kSlow, std::exp(-kDesignStep / config.draft_time)), Eigen::VectorXd::Constant(kDrafts - kSlow, std::exp(-kDesignStep / config.turbulence_time));
  a.block(kX, kX, kDrafts, kDrafts) = keep.asDiagonal();
  a.block(kX + kDrafts, kX, kForces, kDrafts) = hear * force;
  a.bottomRightCorner(kForces, kForces) = (1 - hear) * All::Identity(kForces, kForces);
  All p = All::Zero(kAll, kAll);
  p.block(kX, kX, kDrafts, kDrafts).diagonal() = 1 - keep.array().square();
  for (int k = 0; k < 40; ++k) {  // the sum of all that has come in, twice as long each time
    const All more = a * p * a.transpose();
    p += more;
    a = (a * a).eval();
    if (more.norm() < 1e-9 * p.norm()) {
      break;
    }
  }
  Sway       sway{};
  const auto any = [](const Eigen::Matrix2d& spread) { return std::sqrt(std::max(0.0, spread.selfadjointView<Eigen::Lower>().eigenvalues().maxCoeff())); };
  for (const Vec3& at : config.shape.corners()) {
    Eigen::Matrix<double, 2, kLoad> row = Eigen::Matrix<double, 2, kLoad>::Zero();
    row(0, 0) = row(1, 1) = 1;
    row.middleCols<3>(6) = -(x.load.q.toRotationMatrix() * cross(at)).topRows<2>();
    const Eigen::Matrix2d spread = row * p.topLeftCorner(kLoad, kLoad) * row.transpose();
    sway.corner = std::max(sway.corner, std::sqrt(spread(1, 1))), sway.corner_any = std::max(sway.corner_any, any(spread));
  }
  for (int i = 0; i < 4; ++i) {
    const Eigen::Matrix2d spread = p.block(uavAt(i), uavAt(i), 2, 2);
    sway.aircraft[i] = std::sqrt(spread(1, 1)), sway.aircraft_any[i] = any(spread);
  }
  sway.spread = p.topLeftCorner(kX, kX);
  return sway;
}

namespace {

/// What is left of everything that can go wrong, in one order.
void leftOf(const Vehicle& vehicle, const Model& model, const World& x, const LoadShape& shape, const std::optional<Room>& room, std::vector<double>& left, std::vector<const char*>* names)
{
  left.clear();
  const auto add = [&](const char* what, double much) {
    left.push_back(much);
    if (names != nullptr) {
      names->push_back(what);
    }
  };
  constexpr std::array       kAlong{0.1, 0.25, 0.5, 0.8, 1.1, 1.4, 1.7, 1.95};  // m, of a cable from the load
  constexpr double           kThin = 0.01;                                      // m, half of a cable
  std::array<Vec3, 4>        from, along;
  const Eigen::Quaterniond   back = x.load.q.conjugate();
  for (int i = 0; i < 4; ++i) {
    from[i] = x.load.p + x.load.q * vehicle.load_hooks[i];
    along[i] = (x.uav[i].p + x.uav[i].q * vehicle.uav_hook - from[i]).normalized();
  }
  for (const Vec3& corner : shape.corners()) {
    if (room) {
      add("piano to wall", room->gap(x.load.p + x.load.q * corner));
    }
  }
  if (room) {
    const auto shadow = shape.shadow(x.load.p, x.load.q);
    for (const Eigen::Vector2d& edge : room->outline()) {
      add("piano to wall", besideOutline(shadow, edge));
    }
  }
  for (int i = 0; i < 4; ++i) {
    if (room) {
      add("aircraft to wall", room->gap(x.uav[i].p) - vehicle.span() / 2);
    }
    add("aircraft to piano", shape.distance(back * (x.uav[i].p - x.load.p)) - vehicle.span() / 2);
    add("slack", model.pull(x.load, x.uav[i], i, {}, false).tension);
    add("thrust", vehicle.rotor_max * 4 - x.push[i].thrust);
    for (const double s : kAlong) {
      const Vec3 at = from[i] + s * along[i];
      add("cable to piano", shape.distance(back * (at - x.load.p)) - kThin);
      if (room) {
        add("cable to wall", room->gap(at) - kThin);
      }
      for (int j = 0; j < i; ++j) {
        const double t = std::clamp((at - from[j]).dot(along[j]), 0.0, vehicle.cable_length);
        add("cable to cable", (at - from[j] - t * along[j]).norm() - 2 * kThin);
      }
    }
    for (int j = 0; j < i; ++j) {
      add("aircraft to aircraft", (x.uav[i].p - x.uav[j].p).norm() - vehicle.span());
    }
  }
}

struct Judged
{
  std::vector<double>      left, deviation;
  std::vector<const char*> names;

  Safety safety() const
  {
    Safety worst{1e9, ""};
    for (size_t k = 0; k < left.size(); ++k) {
      if (const double index = left[k] / deviation[k]; index < worst.index) {
        worst = {index, names[k]};
      }
    }
    return worst;
  }
};

Judged judge(const Vehicle& vehicle, const World& at, const LoadShape& shape, const std::optional<Room>& room, const Sway& sway, const SensorSway& sensors)
{
  const Model model(vehicle);
  Judged      judged;
  leftOf(vehicle, model, at, shape, room, judged.left, &judged.names);
  constexpr double    kStep = 1e-4;
  std::vector<double> up, down;
  Eigen::MatrixXd     slope(static_cast<long>(judged.left.size()), kX);
  for (int j = 0; j < kX; ++j) {
    leftOf(vehicle, model, moved(at, kStep * Error::Unit(j)), shape, room, up, nullptr), leftOf(vehicle, model, moved(at, -kStep * Error::Unit(j)), shape, room, down, nullptr);
    for (size_t k = 0; k < up.size(); ++k) {
      slope(static_cast<long>(k), j) = (up[k] - down[k]) / (2 * kStep);
    }
  }
  Error of_sensors = Error::Zero();
  of_sensors.head<3>().setConstant(sensors.load * sensors.load), of_sensors.segment<3>(6).setConstant(sensors.load_turn * sensors.load_turn);
  for (int i = 0; i < 4; ++i) {
    of_sensors.segment<3>(uavAt(i)).setConstant(sensors.aircraft * sensors.aircraft);
    of_sensors.segment<2>(uavAt(i) + 6).setConstant(sensors.aircraft_tilt * sensors.aircraft_tilt);
  }
  for (size_t k = 0; k < judged.left.size(); ++k) {
    const auto row = slope.row(static_cast<long>(k));
    double     square = (row * sway.spread).dot(row);
    // a pull that the sensors' errors would change by the stiffness of a cable is not one: the aircraft give way
    if (const std::string_view what = judged.names[k]; what != "slack" && what != "thrust") {
      square += (row.transpose().array().square() * of_sensors.array()).sum();
    }
    judged.deviation.push_back(std::sqrt(std::max(square, 1e-12)));
  }
  return judged;
}

/// The direction in which the least of some functions grows fastest: the shortest vector in the hull of their slopes. (Frank, Wolfe)
Free steepest(const std::vector<Free>& slopes)
{
  Free here = slopes[0];
  for (int k = 0; k < 200; ++k) {
    const Free&  best = *std::ranges::min_element(slopes, {}, [&](const Free& each) { return each.dot(here); });
    const Free   way = best - here;
    const double gain = -here.dot(way), length = way.squaredNorm();
    if (gain < 1e-6 * here.squaredNorm() || length < 1e-18) {
      break;
    }
    here += std::min(1.0, gain / length) * way;
  }
  return here;
}

}  // namespace

Safety safetyOf(const Vehicle& vehicle, const Hold& hold, const LoadShape& shape, const std::optional<Room>& room, const Sway& sway, const SensorSway& sensors)
{
  return judge(vehicle, hold.knot.x, shape, room, sway, sensors).safety();
}

std::optional<Held> judged(const Vehicle& vehicle, const HoldAsk& ask, const Hold& hold, const SwayOf& sway)
{
  try {
    return Held{hold, safetyOf(vehicle, hold, ask.shape, ask.room, sway(hold))};
  } catch (const std::runtime_error&) {
    return std::nullopt;
  }
}

Held safest(const Vehicle& vehicle, const HoldAsk& ask, const Held& from, const SwayOf& sway, int rounds, double reach, double enough, const HoldLimits& limits)
{
  constexpr int    kInner = 25;
  constexpr double kSlope = 1e-3, kActive = 0.4, kLimit = 0.01;  // N; of the counts, that are taken for the least ones; of a sine and m, by which a limit counts for one
  const Model      model(vehicle);
  Held             best = from;
  bool             steep = false;  // whether the slope of the deviations is asked for: six times the work
  for (int round = 0; round < rounds && best.safety.index < enough; ++round) {
    Judged now;
    try {
      now = judge(vehicle, best.hold.knot.x, ask.shape, ask.room, sway(best.hold), {});
    } catch (const std::runtime_error&) {
      break;
    }
    Push              air = best.hold.air;
    const auto        rest = [&](const Pulls& pulls) { return Hold{restingWith(vehicle, ask.position, ask.attitude, pulls), pulls, air}; };
    // while the formation moves a little its deviations stay, or change in proportion; what is left of everything, and the air on the load, are worked out each time
    const Family      first(vehicle, ask, limits, air);
    const Free        origin = first.nearest(best.hold.pulls);
    Eigen::MatrixXd   change;
    if (steep) {
      constexpr double kFar = 0.3;  // N
      change.setZero(static_cast<long>(now.left.size()), 6);
      for (int j = 0; j < 6; ++j) {
        Hold there = rest(first.pulls(origin + kFar * Free::Unit(j)));
        there.air = ask.air ? ask.air(there.knot.x) : Push{};
        try {
          const Judged its = judge(vehicle, there.knot.x, ask.shape, ask.room, sway(there), {});
          for (size_t k = 0; k < its.left.size(); ++k) {
            change(static_cast<long>(k), j) = (its.deviation[k] - now.deviation[k]) / kFar;
          }
        } catch (const std::runtime_error&) {
        }
      }
    }
    const auto counts = [&](const Hold& hold, std::vector<double>& all) {
      const World& x = hold.knot.x;
      leftOf(vehicle, model, x, ask.shape, ask.room, all, nullptr);
      const Free off = first.nearest(hold.pulls) - origin;
      for (size_t k = 0; k < all.size(); ++k) {
        all[k] /= steep ? std::max(now.deviation[k] + change.row(static_cast<long>(k)).dot(off), 0.4 * now.deviation[k]) : now.deviation[k];
      }
      for (int i = 0; i < 4; ++i) {
        const double tension = hold.pulls.col(i).norm();
        all.push_back((hold.pulls(2, i) / tension - limits.above) / kLimit);
        for (int j = 0; j < i; ++j) {
          all.push_back(((x.uav[i].p - x.uav[j].p).head<2>().norm() - vehicle.span()) / kLimit);
        }
      }
      return *std::ranges::min_element(all);
    };
    const World         begin = best.hold.knot.x;
    Hold                here = best.hold;
    std::vector<double> all, moved_;
    double              least = counts(here, all), step = 1.0;
    for (int inner = 0; inner < kInner && least < enough && step > 1e-3; ++inner) {
      const Family                family(vehicle, ask, limits, air);
      const Free                  z = family.nearest(here.pulls);
      std::vector<Free>           slopes;
      std::vector<size_t>         active;
      for (size_t k = 0; k < all.size(); ++k) {
        if (all[k] < least + kActive) {
          active.push_back(k);
        }
      }
      slopes.resize(active.size());
      for (int j = 0; j < 6; ++j) {
        counts(rest(family.pulls(z + kSlope * Free::Unit(j))), moved_);
        for (size_t k = 0; k < active.size(); ++k) {
          slopes[k][j] = (moved_[active[k]] - all[active[k]]) / kSlope;
        }
      }
      const Free way = steepest(slopes);
      if (way.norm() < 1e-3) {
        break;
      }
      bool better = false;
      for (; !better && step > 1e-3; step *= better ? 1.6 : 0.4) {
        const Hold   there = rest(family.pulls(z + step * way.normalized()));
        const double its = counts(there, moved_);
        double       far = 0;
        for (int i = 0; i < 4; ++i) {
          far = std::max(far, (there.knot.x.uav[i].p - begin.uav[i].p).norm());
        }
        better = its > least + 1e-4 && far < reach;
        if (better) {
          here = there, least = its, all = moved_;
        }
      }
      if (ask.air) {
        air = ask.air(here.knot.x);
      }
    }
    here = restingNear(vehicle, ask, here.pulls);
    const auto there = judged(vehicle, ask, here, sway);
    const double gained = there ? there->safety.index - best.safety.index : -1.0;
    if (gained > 0) {
      best = *there;
    }
    if (gained < 0.1 && !steep) {
      steep = true;
    } else if (gained < 0.05) {
      reach /= 3;
      if (reach < 0.01) {
        break;
      }
    }
  }
  return best;
}

}  // namespace slung_load::whole
