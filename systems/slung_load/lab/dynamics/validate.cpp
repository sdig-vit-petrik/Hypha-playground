/// Flies the Plant with the baseline, writes down the rotor commands, and gives the same commands to the Rig, which is never
/// brought back to the Plant: what is left is the difference of the two simulators.
///   lab/build.sh lab/dynamics/validate.cpp && build/lab/validate > build/lab/dynamics/validate.csv
#include "../baseline.h"
#include "../bench.h"
#include "rig.h"

#include <iostream>

using namespace slung_load;
using namespace slung_load::lab;

int main()
{
  const Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  Rig           rig;
  rig.gravity = vehicle.gravity, rig.load_mass = vehicle.load_mass, rig.load_inertia = vehicle.load_inertia;
  for (int i = 0; i < 4; ++i) {
    Rig::Craft c;
    c.load_hook = vehicle.load_hooks[i];
    rig.craft.push_back(c);
  }
  std::printf("flight,t,load_mm,load_deg,uav_mm,uav_deg,tension_N,tension_min\n");
  for (const std::string name : {"loop", "slack"}) {
    Scenario scenario{name, name == "loop" ? "loop" : "hover", [&](test::Conditions& c) {
                        c.effects.noise = c.effects.mismatch = c.effects.wind = false;
                        if (name == "slack") {
                          c.effects.push = Spell{2.0, 2.4, Vec3(3, 0, 40)};
                        }
                      }};
    const Plan          plan = planOf(vehicle, scenario.flight);
    std::vector<double> x(rig.states());
    std::vector<double> synced(rig.states());  // brought back to the Plant at every step: the difference of one step
    double              worst = 0, one_step = 0;
    const auto          watch = [&](double now, const Plant& plant, const Thrusts& thrusts, const Sight&) {
      const State truth = plant.formation();
      if (now > 1e-9) {
        one_step = std::max(one_step, (Rig::vec(synced.data() + 7) - part(truth, at::velocity)).norm());
        for (int i = 0; i < 4; ++i) {
          one_step = std::max(one_step, (Rig::vec(synced.data() + 13 * (i + 1) + 7) - plant.uav(i).velocity).norm());
        }
      }
      const auto  put = [&](std::vector<double>& x, int b, const Vec3& p, const Eigen::Quaterniond& q, const Vec3& v, const Vec3& w) {
        double* s = x.data() + 13 * b;
        s[0] = p.x(), s[1] = p.y(), s[2] = p.z(), s[3] = q.w(), s[4] = q.x(), s[5] = q.y(), s[6] = q.z();
        s[7] = v.x(), s[8] = v.y(), s[9] = v.z(), s[10] = w.x(), s[11] = w.y(), s[12] = w.z();
      };
      if (now < 1e-9) {
        put(x, 0, part(truth, at::position), attitude(truth), part(truth, at::velocity), part(truth, at::body_rate));
        for (int i = 0; i < 4; ++i) {
          const UavState u = plant.uav(i);
          put(x, i + 1, u.position, u.attitude, u.velocity, u.rate);
          for (int r = 0; r < 4; ++r) {
            x[13 * 5 + 4 * i + r] = plant.rotorSpeeds(i)[r];
          }
        }
      }
      put(synced, 0, part(truth, at::position), attitude(truth), part(truth, at::velocity), part(truth, at::body_rate));
      for (int i = 0; i < 4; ++i) {
        const UavState u = plant.uav(i);
        put(synced, i + 1, u.position, u.attitude, u.velocity, u.rate);
        for (int r = 0; r < 4; ++r) {
          synced[13 * 5 + 4 * i + r] = plant.rotorSpeeds(i)[r];
        }
      }
      double load = (Rig::vec(x.data()) - part(truth, at::position)).norm(), craft = 0, tilt = 0, tension = 0, least = 1e9;
      const double turn = Rig::logarithm(Rig::quat(x.data()).conjugate() * attitude(truth)).norm() * 57.29578;
      for (int i = 0; i < 4; ++i) {
        const UavState u = plant.uav(i);
        craft = std::max(craft, (Rig::vec(x.data() + 13 * (i + 1)) - u.position).norm());
        tilt = std::max(tilt, Rig::logarithm(Rig::quat(x.data() + 13 * (i + 1)).conjugate() * u.attitude).norm() * 57.29578);
        tension = std::max(tension, std::abs(rig.line(x.data(), i).tension - plant.tension(i)));
        least = std::min(least, plant.tension(i));
      }
      worst = std::max(worst, load);
      if (std::lround(now * 1000) % 10 == 0) {
        std::printf("%s,%.3f,%.3e,%.3e,%.3e,%.3e,%.3e,%.2f\n", name.c_str(), now, load * 1000, turn, craft * 1000, tilt, tension, least);
      }
      double commands[16];
      for (int i = 0; i < 16; ++i) {
        commands[i] = thrusts[i / 4][i % 4];
      }
      rig.push = name == "slack" && now >= 2.0 - 1e-9 && now < 2.4 - 1e-9 ? Vec3(3, 0, 40) : Vec3(Vec3::Zero());
      rig.step(x.data(), commands, 0.001);
      rig.step(synced.data(), commands, 0.001);
    };
    Baseline law;
    fly(law, vehicle, plan, scenario, 1, watch);
    std::fprintf(stderr, "%s: the load differs by %.3e mm at most, one step by %.3e m/s\n", name.c_str(), worst * 1000, one_step);
  }
}
