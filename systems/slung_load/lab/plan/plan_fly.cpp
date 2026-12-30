/// Flies any plan file, with any vehicle file, through scenarios of the bench: one CSV line for each flight.
///   lab/build.sh lab/plan/plan_fly.cpp
///   build/lab/plan_fly hold|baseline VEHICLE|- PLAN.csv[,...] SCENARIO[,...] FIRST LAST [TURNS] [LOAD_MASS]
/// TURNS: how often the load goes round (1; 0 for a hover, a transport). The solver of "baseline" is made for the vehicle of
/// config/vehicle.toml, so with another vehicle only "hold" says something.
#include "../baseline.h"
#include "../bench.h"
#include "../hold.h"

#include <filesystem>
#include <sstream>

using namespace slung_load;
using namespace slung_load::lab;

namespace {
std::vector<std::string> split(const std::string& all)
{
  std::vector<std::string> parts;
  std::istringstream       in(all);
  for (std::string part; std::getline(in, part, ',');) parts.push_back(part);
  return parts;
}
}  // namespace

int main(int argc, char** argv)
{
  if (argc < 7) return std::fprintf(stderr, "see the head of plan_fly.cpp\n"), 2;
  const std::string law_name = argv[1], file = argv[2];
  Vehicle           vehicle = Vehicle::load(file == "-" ? VEHICLE_FILE : file);
  const double      turns = argc > 7 ? std::atof(argv[7]) : 1.0;
  if (argc > 8) vehicle.load_mass = std::atof(argv[8]);
  std::vector<Scenario> all = scenarios();
  const auto wind = [](double mean) { return [=](test::Conditions& c) { c.effects.wind_mean = mean; }; };
  all.push_back({"hover_wind9", "hover", wind(9)});
  all.push_back({"loop_wind15", "loop", wind(15)});
  all.push_back({"back_wind9", "back", wind(9)});
  all.push_back({"back_wind12", "back", wind(12)});
  // knocks at any moment of the first 9 s: up on the load, from any side on the load, on the first aircraft
  const auto when = [](test::Conditions& c) { return Random(c.effects.seed + 6000000).uniform(1.0, 9.0); };
  all.push_back({"loop_lift50", "loop", [=](test::Conditions& c) { const double t = when(c); c.effects.push = Spell{t, t + 0.4, Vec3(0, 0, 50)}; }});
  all.push_back({"loop_push20", "loop", [=](test::Conditions& c) {
    const double t = when(c), a = Random(c.effects.seed + 7000000).uniform(0.0, 6.283);
    c.effects.push = Spell{t, t + 0.5, 20 * Vec3(std::cos(a), std::sin(a), 0)};
  }});
  all.push_back({"loop_knock40", "loop", [=](test::Conditions& c) { const double t = when(c); c.effects.knock = Spell{t, t + 0.3, 40 * Vec3(-0.6, -0.6, -0.53)}; }});
  for (Scenario s : scenarios()) {
    if (s.name == "real_loop") s.name = "real_loop_wind9", s.happens = [f = s.happens](test::Conditions& c) { f(c), c.effects.wind_mean = 9; }, all.push_back(s);
  }
  for (const std::string& path : split(argv[3])) {
    const Plan plan = Plan::load(path);
    for (const std::string& name : split(argv[4])) {
      const auto scenario = std::ranges::find(all, name, &Scenario::name);
      if (scenario == all.end()) return std::fprintf(stderr, "no scenario %s\n", name.c_str()), 2;
      for (int seed = std::atoi(argv[5]); seed <= std::atoi(argv[6]); ++seed) {
        std::unique_ptr<Law> law;
        if (law_name == "hold") law = std::make_unique<Hold>();
        else law = std::make_unique<Baseline>();
        const Result r = fly(*law, vehicle, plan, *scenario, static_cast<unsigned>(seed));
        const auto&  s = r.score;
        // as in bench.h, but for the number of turns
        test::Conditions c{};
        c.effects.seed = seed;
        scenario->happens(c);
        const bool broken = c.effects.cut || c.effects.dead;
        const bool around = scenario->flight == "hover" || std::abs(std::abs(s.turn_deg) - 360 * turns) < 60;
        const bool apart = !(s.error_end <= (broken ? 1.0 : 0.5));
        const bool touch = !broken && s.separation_min < vehicle.span();
        const bool lost = apart || touch || (!broken && !around);
        std::printf("%s,%s,%s,%d,%d,%d,%.3f,%.3f,%.3f,%.2f,%.2f,%.0f,%.3f,%.1f,%.0f,%.3f,%.0f\n", std::filesystem::path(path).stem().c_str(), law_name.c_str(),
                    name.c_str(), seed, lost, touch, 100 * s.error_rms, 100 * s.error_max, 100 * s.error_end, s.tension_min, s.tension_max, 1000 * s.slack_max,
                    s.separation_min, s.tilt_max_deg, 1000 * s.saturated_max, r.power, s.turn_deg);
        std::fflush(stdout);
      }
    }
  }
}
