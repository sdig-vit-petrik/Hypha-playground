/// The processor time of each step of the Koopman law, not the time on the wall: what other programs take does not count.   koopman_time SCENARIO SEED
#include "bench.h"
#include "koopman.h"

#include <ctime>

using namespace slung_load;
using namespace slung_load::lab;

namespace {

struct Timed final : KoopmanLaw
{
  Thrusts step(const Sight& sight) override
  {
    const auto    begin = clock_gettime_nsec_np(CLOCK_THREAD_CPUTIME_ID);
    const Thrusts thrusts = KoopmanLaw::step(sight);
    micros.push_back(static_cast<double>(clock_gettime_nsec_np(CLOCK_THREAD_CPUTIME_ID) - begin) / 1000);
    return thrusts;
  }
  std::vector<double> micros;
};

}  // namespace

int main(int, char** argv)
{
  const Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  for (const Scenario& s : scenarios()) {
    if (s.name == argv[1]) {
      Timed law;
      law.micros.reserve(40000);
      fly(law, vehicle, planOf(vehicle, s.flight), s, std::atoi(argv[2]));
      std::ranges::sort(law.micros);
      const auto at = [&](double q) { return law.micros[static_cast<size_t>(q * static_cast<double>(law.micros.size() - 1))]; };
      std::printf("%s: %zu steps, CPU us: median %.1f, p99 %.1f, p99.9 %.1f, p99.99 %.1f, most %.1f\n", argv[1], law.micros.size(), at(0.5), at(0.99), at(0.999), at(0.9999), at(1));
    }
  }
}
