/// @file
/// One flight of the sampling law, every 20 ms: SCENARIO SEED [LIFT_N SECONDS]. The law is set by the S_ variables.

#include "bench.h"
#include "sampling.h"

#include <cstdio>
#include <cstring>
#include <ctime>

using namespace slung_load;
using namespace slung_load::lab;

namespace {

/// Measures the law by the processor time of its thread: right on a busy machine too, but for what others do to the caches.
class Timed final : public Law
{
public:
  explicit Timed(Law& law) : law_(law) {}
  void begin(const Vehicle& vehicle, const Plan& plan, double start) override { law_.begin(vehicle, plan, start); }
  Thrusts step(const Sight& sight) override
  {
    const auto now = [] {
      timespec t{};
      clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
      return 1e6 * static_cast<double>(t.tv_sec) + 1e-3 * static_cast<double>(t.tv_nsec);
    };
    const double from = now();
    const auto   thrusts = law_.step(sight);
    micros.push_back(now() - from);
    return thrusts;
  }
  std::vector<double> micros;

private:
  Law& law_;
};

}  // namespace

int main(int argc, char** argv)
{
  const Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  Scenario      scenario;
  for (const Scenario& s : scenarios()) {
    if (s.name == argv[1]) {
      scenario = s;
    }
  }
  if (argc > 4) {
    const double push = std::atof(argv[3]), until = 2.0 + std::atof(argv[4]);
    scenario.happens = [=](test::Conditions& c) { c.effects.push = Spell{2.0, until, Vec3(0, 0, push)}; };
  }
  const Plan plan = planOf(vehicle, scenario.flight);
  Sampling   law;
  long       k = 0;
  double     mass = 0;
  std::printf("t,ex,ey,ez,seen_off,T1,T2,T3,T4,z1,z2,z3,z4,tilt,sx,sy,sz,gain,mass,wx,wy,ox,oy,tx,ty,cells,old,f1,f2,f3,f4,D,I\n");
  Timed      timed(law);
  const Result r = fly(timed, vehicle, plan, scenario, static_cast<unsigned>(std::atoi(argv[2])),
                       [&](double now, const Plant& plant, const Thrusts& thrusts, const Sight& sight) {
                         mass = plant.loadMass();
                         if (k++ % 20 != 0) {
                           return;
                         }
                         const State x = plant.formation();
                         const Vec3  p = part(x, at::position), e = p - part(plan.state(now), at::position);
                         const auto& w = law.world();
                         std::printf("%.2f,%.2f,%.2f,%.2f,%.3f", now, e.x(), e.y(), e.z(), (Vec3(w.p.x, w.p.y, w.p.z) - p).norm());
                         double tilt = 1;
                         for (int i = 0; i < 4; ++i) {
                           std::printf(",%.0f", plant.tension(i));
                         }
                         for (int i = 0; i < 4; ++i) {
                           std::printf(",%.2f", plant.uav(i).position.z() - p.z());
                           tilt = std::min(tilt, plant.uav(i).attitude.toRotationMatrix()(2, 2));
                         }
                         const auto s = law.shiftAt(now);
                         int        cells = 0;
                         for (int i = 0; i < 4; ++i) {
                           cells += sight.own[i].tension.has_value();
                         }
                         std::printf(",%.0f,%.2f,%.2f,%.2f,%.3f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%.3f", std::acos(tilt) * 57.3, s.p.x, s.p.y, s.p.z, law.gained(),
                                     law.air().load_mass, sight.outside.wind.x(), sight.outside.wind.y(), law.air().wind.x(), law.air().wind.y(), plant.wind().x(), plant.wind().y(), cells, now - sight.formation_time);
                         for (int i = 0; i < 4; ++i) {
                           std::printf(",%.0f", thrusts[i][0] + thrusts[i][1] + thrusts[i][2] + thrusts[i][3]);
                         }
                         std::printf(",%.2f,%.2f\n", law.air().rotor_drag, law.air().inflow);
                       });
  std::ranges::sort(timed.micros);
  const auto at = [&](double q) { return timed.micros[static_cast<size_t>(q * static_cast<double>(timed.micros.size() - 1))]; };
  std::fprintf(stderr, "processor time of a step: median %.1f us, 90 %% %.1f, 99 %% %.1f, 99.9 %% %.1f, most %.1f\n", at(0.5), at(0.9), at(0.99), at(0.999), at(1));
  std::fprintf(stderr, "cells off by %.2f N at most, a cable idle for %.2f s; ", law.cellsOff(), law.idle());
  std::fprintf(stderr, "mass %.2f lost %d rms %.1f cm max %.1f end %.1f tilt %.0f apart %.2f turn %.0f\n", mass, r.lost, 100 * r.score.error_rms, 100 * r.score.error_max,
               100 * r.score.error_end, r.score.tilt_max_deg, r.score.separation_min, r.score.turn_deg);
}
