/// Where the error of the load's place comes from, and how low it could be. Flies the baseline and feeds copies of the filters, each with
/// sensors of its own, on the way:   [CABLES_KNOWN=1] review_estimator SCENARIO FIRST LAST [joint]
/// The errors are taken at the time the estimate is of, not 5 ms later as `known` of the bench is.

#include "baseline.h"
#include "bench.h"

#include <iostream>
#include <map>

using namespace slung_load;
using namespace slung_load::lab;

/// All of it in one filter: four aircraft, the load, the lengths and the stiffness of the cables, the load's mass and the wind. It knows how the
/// plant works and how loud each sensor is, not what was drawn. Its covariance is near the least that any causal estimator can have.
struct Joint
{
  static constexpr int kLoad = 60, kErrors = 87;
  using Error = Eigen::Matrix<double, kErrors, 1>;
  struct Uav
  {
    Vec3 p, v;
    Eigen::Quaterniond q;
    Vec3 bg{Vec3::Zero()}, ba{Vec3::Zero()};
  };
  std::array<Uav, 4>    uav;
  Vec3                  p, v, w;
  Eigen::Quaterniond    q;
  Vec3                  bg{Vec3::Zero()}, ba{Vec3::Zero()}, wind{Vec3::Zero()};
  double                mass{2.0}, stiff{1.0};
  Eigen::Vector4d       length{Eigen::Vector4d::Constant(3.0)};

  Joint moved(const Error& e) const
  {
    Joint x = *this;
    for (int i = 0; i < 4; ++i) {
      const auto d = e.segment<15>(15 * i);
      Uav&       u = x.uav[i];
      u.p += d.segment<3>(0), u.v += d.segment<3>(3), u.q = (turnBy(d.segment<3>(6)) * u.q).normalized();
      u.bg += d.segment<3>(9), u.ba += d.segment<3>(12);
    }
    const auto d = e.segment<27>(kLoad);
    x.p += d.segment<3>(0), x.v += d.segment<3>(3), x.q = (turnBy(d.segment<3>(6)) * x.q).normalized(), x.w += d.segment<3>(9);
    x.bg += d.segment<3>(12), x.ba += d.segment<3>(15), x.wind += d.segment<3>(18), x.mass += d[21], x.stiff += d[22];
    x.length += d.segment<4>(23);
    return x;
  }
  Error from(const Joint& o) const
  {
    Error e;
    for (int i = 0; i < 4; ++i) {
      const Uav &a = uav[i], &b = o.uav[i];
      e.segment<15>(15 * i) << a.p - b.p, a.v - b.v, rotationVector(a.q * b.q.conjugate()), a.bg - b.bg, a.ba - b.ba;
    }
    e.segment<27>(kLoad) << p - o.p, v - o.v, rotationVector(q * o.q.conjugate()), w - o.w, bg - o.bg, ba - o.ba, wind - o.wind, mass - o.mass,
      stiff - o.stiff, length - o.length;
    return e;
  }
  struct Forces
  {
    Eigen::Vector4d tension, range;
    Vec3            force, torque;  ///< world, body
  };
  Forces forces(const Vehicle& vehicle, const std::array<Vec3, 4>& rates) const
  {
    Forces f;
    f.force = vehicle.drag(vehicle.load_area, v, wind), f.torque.setZero();
    for (int i = 0; i < 4; ++i) {
      const Uav&   u = uav[i];
      const Vec3   lever = q * vehicle.load_hooks[i], hook = u.q * vehicle.uav_hook;
      const Vec3   along = u.p + hook - p - lever;
      const Vec3   speed = u.v + (u.q * (rates[i] - u.bg)).cross(hook) - v - (q * w).cross(lever);
      const double l = along.norm(), stretch = l - length[i];
      f.range[i] = l;
      f.tension[i] = stretch > 0 ? std::max(0.0, stiff * vehicle.cable_stiffness * stretch + vehicle.cable_damping * speed.dot(along) / l) : 0.0;
      const Vec3 pull = f.tension[i] / l * along;
      f.force += pull;
      f.torque += vehicle.load_hooks[i].cross(q.conjugate() * pull);
    }
    return f;
  }
};

struct Rms
{
  double squares{0};
  Vec3   sum{Vec3::Zero()};
  long   n{0};
  void   add(const Vec3& e) { squares += e.squaredNorm(), sum += e, ++n; }
  double value() const { return std::sqrt(squares / static_cast<double>(n)); }
  double mean() const { return (sum / static_cast<double>(n)).norm(); }  ///< the part that stays for the flight
};

struct Rig
{
  std::string             name;
  Vehicle                 vehicle;
  Sensors                 sensors;
  std::vector<UavFilter>  uavs;
  std::vector<CellWatch>  watches;
  LoadFilter              load;
  bool                    told_uavs, joint_on;
  std::array<std::optional<UavState>, 4> last;
  ErrorState<Joint>       joint;
  bool                    begun{false}, flying{false};
  Eigen::Matrix<double, 70, 1> mean{Eigen::Matrix<double, 70, 1>::Zero()}, still{Eigen::Matrix<double, 70, 1>::Zero()};
  long                    many{0}, few{0};
  long                    k{0};
  Rms                     error, aged, moved, uav_error, joint_error, joint_uav;
  double                  nees{0}, nees_uav{0}, bound{0}, joint_nees{0};
  std::deque<std::pair<double, State>> wire;

  Rig(std::string n, const Plant& plant, const Vehicle& v, const Vehicle& loud, const Effects& effects, bool told, bool joint_too)
    : name(std::move(n)), vehicle(v), sensors(plant, loud, effects), uavs(4, UavFilter(v)), watches(4, CellWatch(v)), load(v), told_uavs(told),
      joint_on(joint_too)
  {}

  void step(double now, const Plant& plant, bool counts)
  {
    const bool slow = k % 20 == 0;
    flying = counts;
    if (k++ % 2 != 0) {
      return;
    }
    std::array<Imu, 4>    imu;
    std::array<Fix, 4>    fix;
    Eigen::Vector4d       cell, range;
    for (int i = 0; i < 4; ++i) {
      imu[i] = sensors.uavImu(i);
      uavs[i].imu(now, imu[i]);
      if (slow) {
        fix[i] = sensors.fix(i);
        uavs[i].fix(now, fix[i]);
      }
      const auto state = uavs[i].state();
      cell[i] = sensors.tension(i);
      load.uav(i, now, told_uavs ? plant.uav(i) : *state);
      if (watches[i].believes(now, cell[i], {imu[i].accelerometer, sensors.rotorSpeeds(i)}, state->velocity.norm())) {
        load.tension(i, now, cell[i]);
      }
      if (counts) {
        const Vec3 off = state->position - plant.uav(i).position;
        uav_error.add(off);
        nees_uav += off.dot(uavs[i].estimate().p.topLeftCorner<3, 3>().inverse() * off) / 3;
      }
    }
    const Imu own = sensors.loadImu();
    load.imu(now, own);
    for (int i = 0; slow && i < 4; ++i) {
      range[i] = sensors.range(i);
      load.range(i, now, range[i]);
    }
    const auto  state = load.formation();
    const State truth = plant.formation();
    if (joint_on) {
      this->jointly(plant, truth, imu, fix, cell, range, own, slow);
    }
    if (!state || !counts) {
      return;
    }
    const Vec3 at = part(truth, at::position), off = part(*state, at::position) - at;
    error.add(off);
    nees += off.dot(load.estimate().p.topLeftCorner<3, 3>().inverse() * off) / 3;
    wire.emplace_back(now, *state);
    while (wire.size() > 1 && wire[1].first <= now - 0.005 + 1e-9) {
      wire.pop_front();
    }
    const auto& [then, old] = wire.front();
    aged.add(part(old, at::position) - at);
    moved.add(Vec3(part(old, at::position) + (now - then) * part(old, at::velocity)) - at);
    if (joint_on) {
      const Vec3 e = joint.x.p - at;
      joint_error.add(e);
      const Eigen::Matrix3d p = joint.p.block<3, 3>(60, 60);
      bound += p.trace();
      joint_nees += e.dot(p.inverse() * e) / 3;
      for (int i = 0; i < 4; ++i) {
        joint_uav.add(joint.x.uav[i].p - plant.uav(i).position);
      }
    }
  }

  void jointly(const Plant& plant, const State& truth, const std::array<Imu, 4>& imu, const std::array<Fix, 4>& fix, const Eigen::Vector4d& cell,
               const Eigen::Vector4d& range, const Imu& own, bool slow)
  {
    const SensorNoise& noise = vehicle.noise;
    using E = Joint::Error;
    if (!flying) {  // all stands still: what the sensors say is averaged
      for (int i = 0; i < 4; ++i) {
        if (slow) {
          still.segment<7>(16 * i + 4) << fix[i].position, fix[i].velocity, fix[i].heading;
          mean.segment<7>(16 * i + 4) += still.segment<7>(16 * i + 4), mean[16 * i + 3] += range[i];
        }
        mean.segment<3>(16 * i) += imu[i].accelerometer, mean.segment<3>(16 * i + 11) += imu[i].gyro, mean[16 * i + 14] += cell[i];
      }
      mean.segment<3>(64) += own.accelerometer, mean.segment<3>(67) += own.gyro;
      ++many, few += slow;
      return;
    }
    if (!begun) {
      begun = true;
      Joint x;
      for (int i = 0; i < 4; ++i) {
        const UavState u = plant.uav(i);
        x.uav[i].p = u.position, x.uav[i].v = u.velocity, x.uav[i].q = u.attitude;
      }
      x.p = part(truth, at::position), x.v = part(truth, at::velocity), x.w = part(truth, at::body_rate), x.q = attitude(truth);
      E deviation;
      for (int i = 0; i < 4; ++i) {
        deviation.segment<15>(15 * i) << Vec3::Constant(0.05), Vec3::Constant(0.05), Vec3::Constant(0.03), Vec3::Constant(noise.gyro_bias),
          Vec3::Constant(noise.accelerometer_bias);
      }
      // lengths within 1 cm, mass within 5 % and a stiffness from 1 to 2 times: the deviations of those uniform draws
      deviation.segment<27>(60) << Vec3::Constant(0.05), Vec3::Constant(0.05), Vec3::Constant(0.03), Vec3::Constant(0.03),
        Vec3::Constant(noise.gyro_bias), Vec3::Constant(noise.accelerometer_bias), Vec3(1.5, 1.5, 0.5), 0.06, 0.29, Eigen::Vector4d::Constant(0.006);
      x.stiff = 1.5;
      Random draw(12345);
      E      off;
      for (int j = 0; j < Joint::kErrors; ++j) {
        off[j] = j < 72 && j % 15 < 9 ? deviation[j] * draw.normal() : 0;
      }
      // One update with all of that, linearised again until it stays: a stiffness times a stretch, both unknown, is no matter for one linear step.
      using All = Eigen::Matrix<double, 76, 1>;
      All         said = All::Zero(), loud = All::Constant(1e3);
      const double fast = std::sqrt(static_cast<double>(many)), seldom = std::sqrt(static_cast<double>(few));
      for (int i = 0; i < 4; ++i) {
        const int a = 16 * i;
        said.segment<3>(a) = mean.segment<3>(a) / many, loud.segment<3>(a).setConstant(noise.accelerometer / fast);
        said.segment<8>(a + 3) = mean.segment<8>(a + 3) / few;
        loud.segment<8>(a + 3) << noise.range, Vec3::Constant(noise.position), Vec3::Constant(noise.velocity), noise.heading;
        loud.segment<8>(a + 3) /= seldom;
        said.segment<4>(a + 11) = mean.segment<4>(a + 11) / many;
        loud.segment<4>(a + 11) << Vec3::Constant(noise.gyro / fast), noise.tension / fast;
      }
      said.segment<6>(64) = mean.segment<6>(64) / many;
      loud.segment<6>(64) << Vec3::Constant(noise.accelerometer / fast), Vec3::Constant(noise.gyro / fast);
      loud.tail<6>() << Vec3::Constant(0.05), Vec3::Constant(0.01);  // N, N m: what hangs still is in balance
      loud = loud.cwiseMax(1e-4);
      const auto expected = [&](const Joint& at) {
        All e = All::Zero();
        const std::array<Vec3, 4> none{at.uav[0].bg, at.uav[1].bg, at.uav[2].bg, at.uav[3].bg};
        const auto                f = at.forces(vehicle, none);
        const Vec3                up(0, 0, vehicle.gravity);
        for (int i = 0; i < 4; ++i) {
          const auto& u = at.uav[i];
          const Vec3  nose = u.q * Vec3::UnitX();
          e.segment<15>(16 * i) << u.q.conjugate() * up + u.ba, f.range[i], u.p, u.v, std::atan2(nose.y(), nose.x()), u.bg, f.tension[i];
        }
        e.segment<6>(64) << at.q.conjugate() * up + at.ba, at.bg + at.w;
        e.tail<6>() << f.force - vehicle.drag(vehicle.load_area, at.v, at.wind) - at.mass * up, f.torque;
        return e;
      };
      const Joint             first = x.moved(off);
      const Joint::Error      weight = deviation.cwiseAbs2().cwiseInverse();
      Joint                   best = first;
      Eigen::Matrix<double, 87, 87> information;
      for (int iteration = 0; iteration < 20; ++iteration) {
        Eigen::Matrix<double, 76, 87> h;
        for (int j = 0; j < 87; ++j) {
          h.col(j) = (expected(best.moved(1e-5 * E::Unit(j))) - expected(best.moved(-1e-5 * E::Unit(j)))) / 2e-5;
        }
        const Eigen::Matrix<double, 87, 76> hr = h.transpose() * loud.cwiseAbs2().cwiseInverse().asDiagonal();
        information = hr * h;
        information.diagonal() += weight;
        const E step = information.ldlt().solve(hr * (said - expected(best)) - weight.cwiseProduct(best.from(first)));
        best = best.moved(step);
      }
      joint.x = best;
      joint.p = information.inverse();
    } else {
      constexpr double dt = 0.002;
      E                q = E::Zero();
      for (int i = 0; i < 4; ++i) {
        q.segment<15>(15 * i) << Vec3::Constant(1e-10), Vec3::Constant(std::pow(noise.accelerometer * dt, 2)), Vec3::Constant(std::pow(noise.gyro * dt, 2)),
          Vec3::Constant(1e-12), Vec3::Constant(1e-12);
      }
      q.segment<27>(60) << Vec3::Constant(1e-10), Vec3::Constant(std::pow(0.1 * dt, 2)), Vec3::Constant(1e-12), Vec3::Constant(std::pow(0.5 * dt, 2)),
        Vec3::Constant(1e-12), Vec3::Constant(1e-12), Vec3::Constant(0.25 * dt), 1e-10, 1e-8, Eigen::Vector4d::Constant(1e-12);
      std::array<Vec3, 4> rates;
      for (int i = 0; i < 4; ++i) {
        rates[i] = imu[i].gyro;
      }
      joint.predict(
        [&](Joint x) {
          for (int half = 0; half < 2; ++half) {  // as the plant does it, in steps of 1 ms: the forces, the speeds, then the places
            const double h = dt / 2;
            const auto   f = x.forces(vehicle, rates);
            for (int i = 0; i < 4; ++i) {
              auto& u = x.uav[i];
              u.v += h * (u.q * (imu[i].accelerometer - u.ba) - Vec3(0, 0, vehicle.gravity));
              u.p += h * u.v;
              u.q = (u.q * turnBy(h * (imu[i].gyro - u.bg))).normalized();
            }
            x.v += h * (f.force / x.mass - Vec3(0, 0, vehicle.gravity));
            x.w += h * (f.torque - x.w.cross(vehicle.load_inertia.cwiseProduct(x.w))).cwiseQuotient(vehicle.load_inertia);
            x.p += h * x.v;
            x.q = (x.q * turnBy(h * x.w)).normalized();
          }
          return x;
        },
        q);
    }
    std::array<Vec3, 4> rates;
    for (int i = 0; i < 4; ++i) {
      rates[i] = imu[i].gyro;
    }
    Eigen::Matrix<double, 10, 1> fast;
    fast << Vec3::Constant(noise.gyro), Vec3::Constant(1.5 * noise.accelerometer), Eigen::Vector4d::Constant(1.25 * noise.tension);
    joint.correct<10>(
      [&](const Joint& x) {
        const auto                   f = x.forces(vehicle, rates);
        Eigen::Matrix<double, 10, 1> r;
        r << own.gyro - x.bg - x.w, own.accelerometer - x.ba - x.q.conjugate() * f.force / x.mass, cell - f.tension;
        return r;
      },
      fast);
    if (!slow) {
      return;
    }
    Eigen::Matrix<double, 32, 1> seldom;
    for (int i = 0; i < 4; ++i) {
      const Vec3 nose = joint.x.uav[i].q * Vec3::UnitX();
      seldom.segment<7>(7 * i) << Vec3::Constant(noise.position), Vec3::Constant(noise.velocity), nose.head<2>().norm() > 0.3 ? noise.heading : 1e3;
    }
    seldom.tail<4>().setConstant(noise.range);
    joint.correct<32>(
      [&](const Joint& x) {
        Eigen::Matrix<double, 32, 1> r;
        for (int i = 0; i < 4; ++i) {
          const Vec3 nose = x.uav[i].q * Vec3::UnitX();
          r.segment<7>(7 * i) << fix[i].position - x.uav[i].p, fix[i].velocity - x.uav[i].v,
            std::remainder(fix[i].heading - std::atan2(nose.y(), nose.x()), 2 * std::numbers::pi);
        }
        r.tail<4>() = range - x.forces(vehicle, rates).range;
        return r;
      },
      seldom);
  }
};

int main(int argc, char** argv)
{
  if (argc < 4) {
    return 2;
  }
  const Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  const bool    joint = argc > 4;
  const auto    with = [&](auto change) {
    Vehicle v = vehicle;
    change(v.noise);
    return v;
  };
  std::map<std::string, std::array<double, 14>> all;
  std::vector<std::string>                      order;
  int                                           flights = 0;
  for (Scenario scenario : scenarios()) {
    if (scenario.name != argv[1]) {
      continue;
    }
    if (std::getenv("CABLES_KNOWN") != nullptr) {  // the lengths and the stiffness are those of the file
      scenario.happens = [before = scenario.happens](test::Conditions& c) { before(c), c.effects.length_off = 0, c.effects.stiffness_most = 1; };
    }
    for (int seed = std::atoi(argv[2]); seed <= std::atoi(argv[3]); ++seed) {
      Baseline         law;
      std::deque<Rig>  rigs;
      const Effects    effects = [&] {
        test::Conditions c{.effects = everyEffect(static_cast<unsigned>(seed))};
        scenario.happens(c);
        return c.effects;
      }();
      const auto watch = [&](double now, const Plant& plant, const Thrusts&, const Sight&) {
        if (rigs.empty()) {
          rigs.emplace_back("as it is", plant, vehicle, vehicle, effects, false, joint);
          if (!joint) {
            rigs.emplace_back("aircraft known", plant, vehicle, vehicle, effects, true, false);
            rigs.emplace_back("fixes exact", plant, vehicle, with([](SensorNoise& n) { n.position = 1e-4; }), effects, false, false);
            rigs.emplace_back("ranges exact", plant, vehicle, with([](SensorNoise& n) { n.range = 1e-4; }), effects, false, false);
            rigs.emplace_back("cells exact", plant, vehicle, with([](SensorNoise& n) { n.tension = 1e-4; }), effects, false, false);
            rigs.emplace_back("imus exact", plant, vehicle, with([](SensorNoise& n) {
              n.gyro = n.gyro_bias = 1e-5, n.accelerometer = n.accelerometer_bias = 1e-4;
            }), effects, false, false);
          }
          for (Rig& rig : rigs) {
            for (long k = 3000; k > 0; --k) {  // the plant stands still, as in the bench
              rig.step(now - 0.001 * static_cast<double>(k), plant, false);
            }
          }
        }
        for (Rig& rig : rigs) {
          rig.step(now, plant, true);
        }
      };
      const Result flown = fly(law, vehicle, planOf(vehicle, scenario.flight), scenario, static_cast<unsigned>(seed), watch);
      ++flights;
      for (const Rig& r : rigs) {
        if (!all.contains(r.name)) {
          order.push_back(r.name);
        }
        const double n = static_cast<double>(r.error.n);
        const std::array<double, 14> row{100 * r.error.value(), 100 * r.error.mean(), 100 * r.aged.value(), 100 * r.moved.value(), 100 * r.uav_error.value(),
                                         r.nees / n, r.nees_uav / (4 * n), 100 * flown.known, joint ? 100 * r.joint_error.value() : 0,
                                         joint ? 100 * std::sqrt(r.bound / n) : 0, r.joint_nees / n, joint ? 100 * r.joint_uav.value() : 0,
                                         joint ? 100 * r.joint_error.mean() : 0, 100.0 * flown.score.error_rms};
        for (size_t c = 0; c < row.size(); ++c) {
          all[r.name][c] += row[c];
        }
        if (joint) {
          std::printf("seed %d: filter %.2f cm, joint %.2f cm, its bound %.2f cm\n", seed, row[0], row[8], row[9]);
          std::fflush(stdout);
        }
      }
    }
  }
  std::printf("%s, %d flights. cm RMS (3-D) but where said\n%-16s%8s%8s%8s%8s%8s%8s%8s%8s%8s%8s%8s%8s%8s%8s\n", argv[1], flights, "", "error", "stays", "5ms old",
              "+v*5ms", "uav", "NEES", "NEESuav", "bench", "joint", "bound", "NEES", "j.uav", "j.stays", "track");
  for (const std::string& name : order) {
    std::printf("%-16s", name.c_str());
    for (double v : all[name]) {
      std::printf("%8.2f", v / flights);
    }
    std::printf("\n");
  }
}
