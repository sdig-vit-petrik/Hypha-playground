// Flights with some of the effects, one line for each seed:   fly_seeds lag,noise,mismatch,wind,sensed 1 10
// `sensed`: it flies on the filters; `told`: the MPC knows the load's mass and the wind; `airless`: no drag
// NAME=VALUE among the effects sets one: wind=6 (m/s), gusts=2 (m/s RMS), lost=0.5 (of the trajectories),
// late=0.02 (s, of what the aircraft say to the load), mass=0.4 (the most that the load's mass is off), lift=35 (N up on the
// load), knock=40 (N on the first aircraft, towards the load), cell=0.5/-1 (its load cell: factor/offset in N), and in times of
// what plant.h has: mismatch=3
// And with something going wrong (flight.h has the names):    fly_seeds lag,noise,mismatch,wind,sensed 1 10 loop cell
#include "flight.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <string>

int main(int argc, char** argv)
{
  using namespace slung_load;
  if (argc < 4) {
    std::fprintf(stderr, "fly_seeds EFFECTS FIRST LAST [loop|back|hover [FAULT]]\n");
    return 2;
  }
  const std::string effects = argv[1], flight = argc > 4 ? argv[4] : "loop";
  const auto        on = [&](const char* name) { return effects.find(name) != std::string::npos; };
  const Vehicle     vehicle = Vehicle::load(VEHICLE_FILE);
  const Plan        plan = flight == "hover" ? Plan::hover(vehicle, {0, 0, 5})
                                             : Plan::load(flight == "back" ? BACK_PLAN : LOOP_PLAN);
  for (int seed = std::atoi(argv[2]); seed <= std::atoi(argv[3]); ++seed) {
    test::Conditions conditions{.after = flight == "hover" ? 10.0 : 3.0,
                                .effects = {.rotor_lag = on("lag"), .drag = !on("airless"), .noise = on("noise"),
                                            .mismatch = on("mismatch"), .wind = on("wind"), .seed = static_cast<unsigned>(seed)},
                                .told = on("told"),
                                .sensed = on("sensed"),
                                .hold = 3.0};
    std::istringstream words(effects);
    for (std::string word; std::getline(words, word, ',');) {
      const size_t at = word.find('=');
      if (at == std::string::npos) {
        continue;
      }
      const std::string name = word.substr(0, at);
      const double      value = std::atof(word.c_str() + at + 1);
      Effects&          e = conditions.effects;
      if (name == "wind") {
        e.wind_mean = value;
      } else if (name == "gusts") {
        e.wind_turbulence = value;
      } else if (name == "lost") {
        conditions.lost = value;
      } else if (name == "late") {
        conditions.late = value;
      } else if (name == "lift") {
        e.push = Spell{2.0, 2.4, Vec3(0, 0, value)};
      } else if (name == "knock") {
        e.knock = Spell{2.0, 2.3, value * Vec3(-0.6, -0.6, -0.53)};
      } else if (name == "cell") {
        const char* offset = std::strchr(word.c_str(), '/');
        e.cell = Lie{flight == "loop" ? 5.0 : 2.0, 1e9, value, offset != nullptr ? std::atof(offset + 1) : 0.0};
      } else if (name == "mass") {
        e.mass_off = value;
      } else if (name == "mismatch") {
        e.stiffness_most = 1 + value * (e.stiffness_most - 1);
        e.length_off *= value;
        e.mass_off *= value;
        e.thrust_off *= value;
      } else {
        std::fprintf(stderr, "'%s' is nothing to set\n", name.c_str());
        return 2;
      }
    }
    if (argc > 5) {
      const auto& all = test::faults();
      const auto  fault = std::ranges::find_if(all, [&](const test::Fault& f) { return f.name == std::string(argv[5]); });
      if (fault == all.end()) {
        std::fprintf(stderr, "no fault has the name '%s'\n", argv[5]);
        return 2;
      }
      fault->happens(conditions);
    }
    std::printf("%2d ", seed);
    test::fly(vehicle, plan, conditions);
  }
}
