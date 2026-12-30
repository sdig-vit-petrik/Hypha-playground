// The time of a step on the clock of the thread, which stands still while others have the core. The bench measures by the wall.
#include "bench.h"
#include "riccati.h"
#include <ctime>
using namespace slung_load; using namespace slung_load::lab;
struct Timed final : Law
{
  riccati::Riccati    law;
  std::vector<double> micros;
  void begin(const Vehicle& v, const Plan& p, double s) override { law.begin(v, p, s); }
  Thrusts step(const Sight& sight) override
  {
    timespec a, b;
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &a);
    const Thrusts t = law.step(sight);
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &b);
    micros.push_back(1e6 * static_cast<double>(b.tv_sec - a.tv_sec) + 1e-3 * static_cast<double>(b.tv_nsec - a.tv_nsec));
    return t;
  }
};
int main()
{
  const Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  for (const Scenario& s : scenarios()) {
    if (s.name != "loop" && s.name != "loop_wire20" && s.name != "real_loop") continue;
    Timed law;
    law.micros.reserve(100000);
    fly(law, vehicle, planOf(vehicle, s.flight), s, 1);
    std::ranges::sort(law.micros);
    const auto q = [&](double p) { return law.micros[static_cast<size_t>(p * static_cast<double>(law.micros.size() - 1))]; };
    std::printf("%-12s %zu steps: median %.0f, p90 %.0f, p99 %.0f, p99.9 %.0f, max %.0f us of the thread\n", s.name.c_str(), law.micros.size(), q(0.5), q(0.9), q(0.99), q(0.999), q(1.0));
  }
}
