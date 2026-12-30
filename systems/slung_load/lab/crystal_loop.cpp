/// Flies plans through the scenarios of the bench:   ESTIMATOR=joint crystal_loop LAW PLAN.csv[,...] SCENARIO[,...] FIRST LAST        LAW: hold, keep, newton
#include "bench.h"
#include "crystal_flight.h"
#include <filesystem>
#include <sstream>
using namespace slung_load;
using namespace slung_load::lab;
int main(int argc, char** argv)
{
  if (argc < 6) return 2;
  const Vehicle     vehicle = Vehicle::load(VEHICLE_FILE);
  const std::string how = argv[1], which = "," + std::string(argv[3]) + ",";
  std::istringstream files(argv[2]);
  for (std::string file; std::getline(files, file, ',');) {
    const Plan plan = Plan::load(file);
    for (const Scenario& scenario : scenarios()) {
      if (which.find("," + scenario.name + ",") == std::string::npos) continue;
      for (int seed = std::atoi(argv[4]); seed <= std::atoi(argv[5]); ++seed) {
        crystal::Shaper law(crystal::howOf(how));
        std::ofstream trace;
        if (const char* name = std::getenv("TRACE")) trace.open(name);
        long   k = 0;
        Result r = fly(law, vehicle, plan, scenario, static_cast<unsigned>(seed), [&](double now, const Plant& plant, const Thrusts& t, const Sight& s) {
          if (!trace.is_open() || k++ % 20) return;
          const State x = plant.formation(), w = plan.state(now);
          const Vec3  e = 100 * (x.head<3>() - w.head<3>());
          trace << now << ',' << e.x() << ',' << e.y() << ',' << e.z();
          for (int i = 0; i < 4; ++i) trace << ',' << x[at::tension(i)] << ',' << w[at::tension(i)] << ',' << t[i][0] + t[i][1] + t[i][2] + t[i][3];
          trace << ',' << plant.loadMass() << ',' << s.outside.load_mass << '\n';
        });
        const auto& s = r.score;
        std::ranges::sort(r.micros);
        const auto q = [&](double p) { return r.micros[static_cast<size_t>(p * static_cast<double>(r.micros.size() - 1))]; };
        std::printf("%s,%s,%s,%d,%d,%.2f,%.2f,%.2f,%.4f,%.3f,%.3f,%.2f,%.2f,0,0,0,0,%.1f,%.1f,%.1f\n", how.c_str(), std::filesystem::path(file).stem().c_str(), scenario.name.c_str(), seed, r.lost,
                    100 * s.error_rms, 100 * s.error_end, 100 * s.error_max, r.power, s.separation_min, s.slack_max, s.tension_min, 100 * r.known, q(0.5), q(0.999), q(1));
        if (r.lost) std::fprintf(stderr, "lost: %s seed %d turn %.0f deg end %.2f m apart %.2f\n", scenario.name.c_str(), seed, s.turn_deg, s.error_end, s.separation_min);
        std::fflush(stdout);
      }
    }
  }
}
