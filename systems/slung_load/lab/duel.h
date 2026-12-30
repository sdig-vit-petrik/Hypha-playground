#pragma once

/// @file
/// The command line of the bench:   PROGRAM SCENARIO[,SCENARIO...]|all FIRST_SEED LAST_SEED
/// One CSV line for each flight, and a summary for each scenario on stderr. lab/duel.sh runs it on several cores.

#include "bench.h"

#include <iostream>

namespace slung_load::lab {

inline int duel(int argc, char** argv, const std::string& law_name, const std::function<std::unique_ptr<Law>()>& make)
{
  if (argc < 4) {
    std::fprintf(stderr, "%s SCENARIO[,SCENARIO...]|all FIRST LAST\n", argv[0]);
    for (const Scenario& s : scenarios()) {
      std::fprintf(stderr, "  %s\n", s.name.c_str());
    }
    return 2;
  }
  const std::string which = "," + std::string(argv[1]) + ",";
  const Vehicle     vehicle = Vehicle::load(VEHICLE_FILE);
  for (const Scenario& scenario : scenarios()) {
    if (which != ",all," && which.find("," + scenario.name + ",") == std::string::npos) {
      continue;
    }
    const Plan plan = planOf(vehicle, scenario.flight);
    for (int seed = std::atoi(argv[2]); seed <= std::atoi(argv[3]); ++seed) {
      const auto law = make();
      Result     r = fly(*law, vehicle, plan, scenario, static_cast<unsigned>(seed));
      std::ranges::sort(r.micros);
      const auto quantile = [&](double q) { return r.micros[static_cast<size_t>(q * static_cast<double>(r.micros.size() - 1))]; };
      const auto& s = r.score;
      std::printf("%s,%s,%d,%d,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.0f,%.3f,%.1f,%.0f,%.3f,%.4f,%.1f,%.1f,%.1f\n", law_name.c_str(),
                  scenario.name.c_str(), seed, r.lost, 100 * s.error_rms, 100 * s.error_max, 100 * s.error_end, 100 * r.known, s.tension_min,
                  s.tension_max, 1000 * s.slack_max, s.separation_min, s.tilt_max_deg, 1000 * s.saturated_max, r.power, r.jerkiness,
                  quantile(0.5), quantile(0.999), quantile(1.0));
      std::fflush(stdout);
    }
  }
  return 0;
}

}  // namespace slung_load::lab
