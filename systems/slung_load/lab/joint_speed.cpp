/// How long JointFilter needs for a step: the ticks of a flight are kept, then given to it once more with nothing between.
#include "bench.h"
#include "hold.h"
#include "joint_onboard.h"
using namespace slung_load; using namespace slung_load::lab;
template<class Filter>
void measure(const char* name, const Vehicle& vehicle, const std::vector<Tick>& ticks, int rounds)
{
  std::vector<double> each[2], best(ticks.size(), 1e9);
  for (int round = 0; round < rounds; ++round) {
    auto filter = std::make_unique<Filter>(vehicle);
    for (size_t k = 0; k < ticks.size(); ++k) {
      const auto begin = std::chrono::steady_clock::now();
      filter->step(ticks[k]);
      const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - begin).count();
      if (k > 500) each[ticks[k].aircraft[0].fix.has_value()].push_back(us);
      best[k] = std::min(best[k], us);
    }
  }
  for (int fix = 0; fix < 2; ++fix) {
    std::ranges::sort(each[fix]);
    const auto at = [&](double q) { return each[fix][static_cast<size_t>(q * static_cast<double>(each[fix].size() - 1))]; };
    std::printf("%-12s%-10s p50 %.1f us, p99 %.1f, p99.9 %.1f\n", name, fix ? "with fixes" : "without", at(0.5), at(0.99), at(0.999));
  }
  std::ranges::sort(best);
  std::printf("%-12sbest of %d for each tick: p50 %.1f, p99.9 %.1f us\n", name, rounds, best[best.size() / 2], best[best.size() * 999 / 1000]);
}
int main(int argc, char** argv)
{
  const Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  std::vector<Tick> ticks;
  std::optional<JointOnboard> rig;
  Scenario s = *std::ranges::find(scenarios(), std::string(argc > 1 ? argv[1] : "real_loop"), &Scenario::name);
  test::Conditions c{.effects = everyEffect(3)}; s.happens(c);
  Hold law;
  fly(law, vehicle, planOf(vehicle, s.flight), s, 3, [&](double now, const Plant& plant, const Thrusts&, const Sight&) {
    if (!rig) { rig.emplace(plant, vehicle, c.effects); for (long k = 3000; k > 0; --k) if (const Tick* t = rig->step(now - 0.001 * k)) ticks.push_back(*t); }
    if (const Tick* t = rig->step(now)) ticks.push_back(*t);
  });
  const int rounds = argc > 2 ? std::atoi(argv[2]) : 5;
  measure<JointFilter>("JointFilter", vehicle, ticks, rounds);
  measure<JointPair>("JointPair", vehicle, ticks, rounds);
}
