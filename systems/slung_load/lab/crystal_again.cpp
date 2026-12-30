/// Loop after loop: what the first one taught, for the second.     ESTIMATOR=joint crystal_again PLAN.csv SCENARIO[,...] FIRST LAST
///   first     the Riccati law on the plan as it is, with the vehicle of the file
///   told      again, the law made for the mass that was learnt
///   thought   again, and the formation thought over (crystal_chain.h) for that mass and that wind
///   blind     the formation thought over for the mass of the file and no wind
#include "crystal_bench.h"
#include "riccati.h"
#include <filesystem>
#include <sstream>
using namespace slung_load;
using namespace slung_load::lab;
namespace {
struct Given : Law
{
  Vehicle v; Plan p; riccati::Riccati inner;
  Given(const Vehicle& v, const Plan& p) : v(v), p(p) {}
  void begin(const Vehicle&, const Plan&, double start) override { inner.begin(v, p, start); }
  Thrusts step(const Sight& s) override { return inner.step(s); }
};
}
int main(int argc, char** argv)
{
  if (argc < 5) return 2;
  const Vehicle     vehicle = Vehicle::load(VEHICLE_FILE);
  const Plan        plan = Plan::load(argv[1]);
  const std::string which = "," + std::string(argv[2]) + ",", name = std::filesystem::path(argv[1]).stem().string();
  crystal::Rethink  think;
  if (std::getenv("DUMP")) {
    const Plan p = think.plan(vehicle, plan, 2.0, Vec3::Zero(), true, true);
    for (double t = 0; t < plan.duration() + 0.01; t += 0.05) {
      const State a = plan.state(t), b = p.state(t);
      std::printf("%.2f", t);
      for (int j : {13, 14, 15, 16, 17, 18, 19, 20, 21, 22}) std::printf("  %.3f/%.3f", a[j], b[j]);
      std::printf("\n");
    }
    return 0;
  }
  for (const Scenario& scenario : scenarios()) {
    if (which.find("," + scenario.name + ",") == std::string::npos) continue;
    for (int seed = std::atoi(argv[3]); seed <= std::atoi(argv[4]); ++seed) {
      Outside learnt = vehicle.still();
      const auto go = [&](const char* how, const Vehicle& v, const Plan& p, const Plan& shown) {
        Given law(v, p);
        const Result r = fly(law, vehicle, shown, scenario, static_cast<unsigned>(seed), [&](double, const Plant&, const Thrusts&, const Sight& s) { if (std::string(how) == "first") learnt = s.outside; });
        const auto& s = r.score;
        std::printf("%s,%s,%s,%d,%d,%.2f,%.2f,%.2f,%.4f,%.3f,%.3f,%.2f,%.2f,0,0,0,0,%.1f,%.1f,%.1f\n", how, name.c_str(), scenario.name.c_str(), seed, r.lost, 100 * s.error_rms, 100 * s.error_end, 100 * s.error_max, r.power,
                    s.separation_min, s.slack_max, s.tension_min, 100 * r.known, think.ms, think.before, think.after);
        std::fflush(stdout);
      };
      if (!std::getenv("ONLY")) go("first", vehicle, plan, plan);
      Vehicle told = vehicle;
      told.load_mass = learnt.load_mass;
      if (!std::getenv("ONLY")) go("told", told, think.plan(vehicle, plan, learnt.load_mass, learnt.wind, false, true), plan);
      const Plan p = think.plan(vehicle, plan, learnt.load_mass, learnt.wind, true, true), shown = think.plan(vehicle, plan, learnt.load_mass, learnt.wind, true, false);
      if (!std::getenv("ONLY")) go("thought", told, p, shown);
      if (std::getenv("BLIND")) {
        const Plan b = think.plan(vehicle, plan, vehicle.load_mass, Vec3::Zero(), true, true);
        go("blind", vehicle, b, b);
      }
    }
  }
}
