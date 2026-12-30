/// Flights to learn from, with the truth of the plant: the load and the mean forces of its cables every 5 ms, as CSV.
///   koopman_data SCENARIO FIRST LAST [EXCITATION_N]      (seeds 100 to 400)
/// Columns: seed, t, load p v q(wxyz) w(body), four pulls on the load (world), wind, four believed other forces on the aircraft, believed push, the force on the load that
/// nothing in the model explains (truth).
#include "bench.h"
#include "koopman.h"
#include "slung_load/random.h"

using namespace slung_load;
using namespace slung_load::lab;

namespace {

/// The law with something on top of it: every rotor gets more or less for some time.
struct Excited final : KoopmanLaw
{
  Excited(unsigned seed, double newtons) : random(seed), size(newtons) {}
  Thrusts step(const Sight& sight) override
  {
    Thrusts u = KoopmanLaw::step(sight);
    if (size > 0 && sight.time > 0) {
      if (--left <= 0) {
        left = static_cast<int>(random.uniform(15, 80));
        for (Rotors& r : more) {
          const double all = random.uniform(-size, size);
          for (double& one : r) {
            one = all + 0.2 * random.uniform(-size, size);
          }
        }
      }
      for (int i = 0; i < 4; ++i) {
        for (int r = 0; r < 4; ++r) {
          u[i][r] += more[i][r];
        }
      }
    }
    return u;
  }
  Random  random;
  double  size;
  int     left{0};
  Thrusts more{};
};

}  // namespace

int main(int argc, char** argv)
{
  const Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  for (const Scenario& s : scenarios()) {
    if (s.name != argv[1]) {
      continue;
    }
    const Plan plan = planOf(vehicle, s.flight);
    for (int seed = std::atoi(argv[2]); seed <= std::atoi(argv[3]); ++seed) {
      Excited                     law(seed, argc > 4 ? std::atof(argv[4]) : 0.0);
      long                        k = 0;
      Eigen::Matrix<double, 12, 1> sum = Eigen::Matrix<double, 12, 1>::Zero();
      State                       last = State::Zero();
      std::array<double, 14>      begin{};
      Vec3                        rest = Vec3::Zero();
      const Result r = fly(law, vehicle, plan, s, seed, [&](double t, const Plant& plant, const Thrusts&, const Sight&) {
        const State x = plant.formation();
        if (k % 5 == 0) {
          if (k > 0) {
            std::printf("%d", seed);
            for (double v : begin) {
              std::printf(",%.6g", v);
            }
            for (double v : sum) {
              std::printf(",%.6g", v / 5);
            }
            const auto put = [](const Vec3& v) { std::printf(",%.4g,%.4g,%.4g", v.x(), v.y(), v.z()); };
            put(plant.wind());
            for (const Vec3& f : law.unknown().other) {
              put(f);
            }
            put(law.unknown().push);
            put(rest / 4);  // the first step of the five has the force of the step before
            std::printf("\n");
          }
          begin[0] = t;
          std::copy_n(x.data(), 13, begin.begin() + 1);
          sum.setZero();
          rest.setZero();
        }
        for (int i = 0; i < 4; ++i) {
          sum.segment<3>(3 * i) -= x[at::tension(i)] * part(x, at::cable(i));
        }
        if (k % 5 != 0) {
          Vec3 pulls = Vec3::Zero();
          for (int i = 0; i < 4; ++i) {
            pulls -= last[at::tension(i)] * part(last, at::cable(i));
          }
          rest += plant.loadMass() * (attitude(last) * plant.specificForce(0)) - pulls -
                  vehicle.drag(vehicle.load_area, part(last, at::velocity), plant.wind());
        }
        last = x;
        ++k;
      });
      std::fprintf(stderr, "%d lost %d rms %.2f cm\n", seed, r.lost, 100 * r.score.error_rms);
    }
  }
}
