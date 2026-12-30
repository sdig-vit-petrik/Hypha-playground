/// The bench's hover scenarios without anybody who looks at the load: each aircraft only holds its own place, with cones of any width.
///   lab/build.sh lab/dynamics/hold.cpp && build/lab/hold hold|baseline SCENARIO[,...] FIRST LAST [PLAN.csv]
/// HOOKS=x,y,z ties the cables elsewhere.
#include "../baseline.h"
#include "../bench.h"

using namespace slung_load;
using namespace slung_load::lab;

class Hold final : public Law
{
public:
  void begin(const Vehicle& vehicle, const Plan& plan, double start) override
  {
    controllers_.assign(4, UavController(vehicle, test::kGains));
    for (int i = 0; i < 4; ++i) {
      controllers_[i].follow(ownPath(vehicle, plan, start, i));
    }
  }
  Thrusts step(const Sight& sight) override
  {
    if (k_++ % 2 == 0) {
      for (int i = 0; i < 4; ++i) {
        const Aircraft& a = sight.own[i];
        last_[i] = controllers_[i].step(sight.time, a.state, a.tension, a.felt).value_or(last_[i]);
      }
    }
    return last_;
  }

private:
  std::vector<UavController> controllers_;
  Thrusts                    last_{};
  long                       k_{0};
};

int main(int argc, char** argv)
{
  Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  if (const char* hooks = std::getenv("HOOKS")) {  // "x,y,z": where the cables are tied; not for the MPC, which has its own
    double a = 0, b = 0, c = 0;
    std::sscanf(hooks, "%lf,%lf,%lf", &a, &b, &c);
    vehicle.load_hooks = {Vec3(a, b, c), Vec3(a, -b, c), Vec3(-a, -b, c), Vec3(-a, b, c)};
  }
  const std::string which = "," + std::string(argv[2]) + ",";
  std::vector<Scenario> all = scenarios();
  all.push_back({"hover_wind9", "hover", [](test::Conditions& c) { c.effects.wind_mean = 9; }});
  for (const Scenario& scenario : all) {
    if (which.find("," + scenario.name + ",") == std::string::npos) {
      continue;
    }
    const Plan plan = argc > 5 ? Plan::load(argv[5]) : planOf(vehicle, scenario.flight);
    int        lost = 0, count = 0;
    double     rms = 0, most = 0, slack = 0, power = 0, tilt = 0;
    for (int seed = std::atoi(argv[3]); seed <= std::atoi(argv[4]); ++seed) {
      std::unique_ptr<Law> law;
      if (std::string(argv[1]) == "hold") law = std::make_unique<Hold>();
      else law = std::make_unique<Baseline>();
      const Result r = fly(*law, vehicle, plan, scenario, static_cast<unsigned>(seed));
      ++count, lost += r.lost;
      if (!r.lost) {
        rms += r.score.error_rms, most = std::max(most, r.score.error_max), slack = std::max(slack, r.score.slack_max), power += r.power;
        tilt = std::max(tilt, r.score.tilt_max_deg);
      }
    }
    const int good = std::max(1, count - lost);
    std::printf("%-14s %-9s lost %2d of %d, rms %6.2f cm, worst %6.1f cm, slack %4.0f ms, tilt %3.0f deg, power %.3f\n", scenario.name.c_str(), argv[1], lost, count,
                100 * rms / good, 100 * most, 1000 * slack, tilt, power / good);
    std::fflush(stdout);
  }
}
