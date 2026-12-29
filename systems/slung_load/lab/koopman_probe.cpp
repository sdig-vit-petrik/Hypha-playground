/// One flight, every 10 ms: the truth, the plan, and what the law believes.   koopman_probe SCENARIO SEED
#include "bench.h"
#include "koopman.h"

#include <cstdio>

using namespace slung_load;
using namespace slung_load::lab;

int main(int, char** argv)
{
  const Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  for (const Scenario& s : scenarios()) {
    if (s.name != argv[1]) {
      continue;
    }
    const Plan plan = planOf(vehicle, s.flight);
    KoopmanLaw law;
    long       k = 0;
    const Result r = fly(law, vehicle, plan, s, std::atoi(argv[2]), [&](double t, const Plant& plant, const Thrusts& u, const Sight& sight) {
      if (k++ % 10 != 0) {
        return;
      }
      const State x = plant.formation();
      const auto& b = law.believed();
      const Vec3  p = part(x, at::position), w = part(plan.state(t), at::position);
      std::printf("%.3f", t);
      const auto put = [](const auto& v) {
        for (int j = 0; j < v.size(); ++j) {
          std::printf(",%.4f", v[j]);
        }
      };
      put(Vec3(p - w)), put(Vec3(b.p - p)), put(Vec3(part(sight.formation, at::position) - p));
      put(Vec3(b.v - part(x, at::velocity)));
      put(Vec3(rotationVector(b.q * attitude(x).conjugate())));
      put(Vec3(b.w - attitude(x) * part(x, at::body_rate)));
      put(Vec3(b.uav[0].p - plant.uav(0).position)), put(Vec3(b.uav[0].v - plant.uav(0).velocity));
      for (int i = 0; i < 4; ++i) {
        std::printf(",%.3f", x[at::tension(i)]);
      }
      for (int i = 0; i < 4; ++i) {
        std::printf(",%.3f", u[i][0] + u[i][1] + u[i][2] + u[i][3]);
      }
      put(law.unknown().wind), put(plant.wind()), put(law.unknown().push);
      std::printf(",%.4f,%.4f,%.4f,%.4f,%.4f\n", law.unknown().mass, plant.loadMass(), law.unknown().factor[0], plant.thrustFactor(0), law.unknown().longer[0]);
      if (std::getenv("PROBE_T")) {
        std::fprintf(stderr, "%.2f T", t);
        for (int i = 0; i < 4; ++i) {
          Vec3 a, c;
          std::fprintf(stderr, " %.1f/%.1f/%s f%.2f/%.2f l%.1f", x[at::tension(i)], koopman::Model{vehicle}.tension(b, law.unknown(), i, a, c),
                       sight.heard[i].tension ? "ok" : "--", law.unknown().factor[i], plant.thrustFactor(i), 1000 * law.unknown().longer[i]);
        }
        std::fprintf(stderr, " stiff %.2f flap %.2f inflow %.2f age %.3f\n", law.unknown().stiff, law.unknown().flap, law.unknown().inflow, sight.time - sight.formation_time);
      }
    });
    std::fprintf(stderr, "lost %d rms %.2f cm max %.2f known %.2f Tmin %.2f\n", r.lost, 100 * r.score.error_rms, 100 * r.score.error_max, 100 * r.known,
                 r.score.tension_min);
  }
}
