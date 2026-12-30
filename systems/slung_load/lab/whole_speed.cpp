/// How long a step takes, by the processor time of the thread:   ESTIMATOR=joint whole_speed [SCENARIOS] [SEED]
/// The filter and the law, then the parts of each. A step is 1 ms; the samples come, and the filter runs, in every second one.
#ifndef JOINT_STAGES
#define JOINT_STAGES
#endif
#include "bench.h"
#include "whole.h"

using namespace slung_load;
using namespace slung_load::lab;

namespace {
void show(const char* name, std::vector<double> t)
{
  if (t.empty()) return;
  std::ranges::sort(t);
  const auto at = [&](double q) { return t[static_cast<size_t>(q * static_cast<double>(t.size() - 1))]; };
  double sum = 0;
  for (double x : t) sum += x;
  std::printf("  %-34s %7.1f %7.1f %7.1f %7.1f %7.1f %8.1f\n", name, sum / static_cast<double>(t.size()), at(0.5), at(0.9), at(0.99), at(0.999), at(1.0));
}
}  // namespace

int main(int argc, char** argv)
{
  const Vehicle     vehicle = Vehicle::load(VEHICLE_FILE);
  const std::string which = "," + std::string(argc > 1 ? argv[1] : "loop,real_loop") + ",";
  const unsigned    seed = argc > 2 ? static_cast<unsigned>(std::atoi(argv[2])) : 1;
  double            cost = 1e9;
  for (int k = 0; k < 1000; ++k) {
    const double a = processorTime();
    cost = std::min(cost, processorTime() - a);
  }
  std::printf("us of the processor; reading the clock costs %.2f, and is not taken off\n  %-34s %7s %7s %7s %7s %7s %8s\n", cost, "", "mean", "50 %", "90 %", "99 %", "99.9 %", "most");
  for (const Scenario& scenario : scenarios()) {
    if (which.find("," + scenario.name + ",") == std::string::npos) continue;
    const Plan   plan = planOf(vehicle, scenario.flight);
    whole::Whole law;
    stages().clear();
    const Result r = fly(law, vehicle, plan, scenario, seed);
    std::printf("%s\n", scenario.name.c_str());
    std::vector<double> filter, both, all;
    for (size_t k = 0; k < r.law_cpu.size(); ++k) {
      if (r.joint_cpu[k] > 0) filter.push_back(r.joint_cpu[k]), both.push_back(r.joint_cpu[k] + r.law_cpu[k]);
      all.push_back(r.joint_cpu[k] + r.law_cpu[k]);
    }
    show("filter, when it runs", filter), show("law", r.law_cpu), show("both, when the filter runs", both), show("both, every step", all);
    for (const auto& [name, times] : stages()) show((std::string("  ") + name).c_str(), times);
  }
}
