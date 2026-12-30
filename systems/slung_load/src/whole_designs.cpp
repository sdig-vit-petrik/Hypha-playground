/// Makes the designs that formation_controller flies, for each plan nine of 20 MB, where it looks for them. Those that are there are left as they are.
///
///   whole_designs vehicle.toml PLAN.csv [PLAN.csv ...]      into $XDG_CACHE_HOME/slung_load or ~/.cache/slung_load
#include "slung_load/whole_design.h"

#include <chrono>
#include <cstdio>
#include <exception>

int main(int argc, char** argv)
{
  using namespace slung_load;
  if (argc < 3) {
    std::fprintf(stderr, "whole_designs vehicle.toml PLAN.csv [PLAN.csv ...]\n");
    return 2;
  }
  try {
    const Vehicle     vehicle = Vehicle::load(argv[1]);
    const std::string folder = whole::designFolder();
    std::map<std::string, Plan> plans;
    for (int k = 2; k < argc; ++k) {
      plans.emplace(argv[k], Plan::load(argv[k]));
    }
    std::printf("The designs of %zu plans, in %s; the first time this takes minutes\n", plans.size(), folder.c_str());
    std::fflush(stdout);
    const auto begin = std::chrono::steady_clock::now();
    whole::makeCourses(vehicle, plans, folder);
    std::printf("Made or found in %.1f s\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count());
  } catch (const std::exception& error) {
    std::fprintf(stderr, "whole_designs: %s\n", error.what());
    return 1;
  }
  return 0;
}
