// The loop with some of the effects, one line for each seed:   fly_seeds lag,noise,mismatch,wind 1 10
// `sensed`: it flies on the filters; `told`: the MPC knows the load's mass and the wind; `airless`: no drag
#include "flight.h"

#include <cstdio>
#include <cstdlib>
#include <string>

int main(int argc, char** argv)
{
  using namespace slung_load;
  if (argc < 4) {
    std::fprintf(stderr, "fly_seeds EFFECTS FIRST LAST [loop|back|hover]\n");
    return 2;
  }
  const std::string effects = argv[1], flight = argc > 4 ? argv[4] : "loop";
  const auto        on = [&](const char* name) { return effects.find(name) != std::string::npos; };
  const Vehicle     vehicle = Vehicle::load(VEHICLE_FILE);
  const Plan        plan = flight == "hover" ? Plan::hover(vehicle, {0, 0, 5})
                                             : Plan::load(flight == "back" ? BACK_PLAN : LOOP_PLAN);
  for (int seed = std::atoi(argv[2]); seed <= std::atoi(argv[3]); ++seed) {
    std::printf("%2d ", seed);
    test::fly(vehicle, plan,
              {.after = flight == "hover" ? 10.0 : 3.0,
               .effects = {.rotor_lag = on("lag"), .drag = !on("airless"), .noise = on("noise"), .mismatch = on("mismatch"),
                           .wind = on("wind"), .seed = static_cast<unsigned>(seed)},
               .told = on("told"),
               .sensed = on("sensed"),
               .hold = 3.0});
  }
}
