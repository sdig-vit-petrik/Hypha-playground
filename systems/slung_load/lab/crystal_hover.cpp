/// Hovers in changing worlds:   crystal_hover LAW CONE EVENT[,EVENT...]|all FIRST LAST [real]      LAW: hold, keep, newton, flow, own
#include "crystal_bench.h"
#include "riccati.h"
#include "baseline.h"
#include <iostream>
#include <unistd.h>
using namespace slung_load;
using namespace slung_load::lab;
int main(int argc, char** argv)
{
  if (argc < 6) return 2;
  const Vehicle     vehicle = Vehicle::load(VEHICLE_FILE);
  const std::string how = argv[1], which = "," + std::string(argv[3]) + ",";
  const double      cone = std::atof(argv[2]);
  const Plan        plan = crystal::hoverAt(vehicle, cone);
  const bool        harsh = argc > 6;
  std::ofstream     trace;
  if (const char* file = std::getenv("TRACE")) trace.open(file);
  for (const auto& event : crystal::events()) {
    if (which != ",all," && which.find("," + event.name + ",") == std::string::npos) continue;
    for (int seed = std::atoi(argv[4]); seed <= std::atoi(argv[5]); ++seed) {
      crystal::Shaper      law(crystal::howOf(how));
      std::unique_ptr<Law> other;
      if (how == "riccati") other = std::make_unique<riccati::Riccati>();
      if (how == "baseline") other = std::make_unique<Baseline>();
      if (other) law.begin(vehicle, plan, 0);
      long            k = 0;
      const auto peek = [&](double now, const Plant& plant, const Sight& s) {
        if (!trace || k++ % 20) return;
        const State x = plant.formation();
        trace << now << ',' << event.wind(now) << ',' << 100 * (x.head<3>() - Vec3(0, 0, 5)).norm();
        const auto f = law.wanted(0);
        for (int i = 0; i < 4; ++i) trace << ',' << std::acos(-x[at::cable(i) + 2]) * 57.2958 << ',' << x[at::tension(i)] << ',' << std::acos(f(2, i) / f.col(i).norm()) * 57.2958;
        trace << ',' << s.outside.load_mass << ',' << s.outside.wind.norm() << ',' << (s.learnt ? s.learnt->push.norm() : 0) << ',' << std::sqrt(law.vary().trace()) << ',' << law.curve() << ',' << law.last().margin << '\n';
      };
      auto r = crystal::flyEvent(other ? *other : law, vehicle, plan, event, seed, harsh, peek);
      std::ranges::sort(r.micros);
      const auto q = [&](double p) { return r.micros[static_cast<size_t>(p * (r.micros.size() - 1))]; };
      std::printf("%s,%.0f,%s,%d,%d,%.2f,%.2f,%.2f,%.4f,%.3f,%.3f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f\n", how.c_str(), cone, event.name.c_str(), seed, r.lost, 100 * r.rms, 100 * r.late, 100 * r.most, r.power,
                  r.apart, r.slack, r.tension_min, 100 * r.known, r.cone[0], r.cone[1], r.cone[2], r.cone[3], q(0.5), q(0.999), q(1));
      std::fflush(stdout);
    }
  }
}
