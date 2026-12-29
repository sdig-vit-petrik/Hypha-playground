/// Do the tensions that the law foresees come true?   koopman_ahead SCENARIO SEED
#include "bench.h"
#include "koopman.h"
using namespace slung_load;
using namespace slung_load::lab;
struct Look : KoopmanLaw { Eigen::Matrix<float, koopman::Horizon::kRows, 1> f() const { return foreseen_; } };
int main(int, char** argv)
{
  const Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  for (const Scenario& s : scenarios()) {
    if (s.name != argv[1]) continue;
    const Plan plan = planOf(vehicle, s.flight);
    Look law;
    std::vector<Eigen::Vector4d> t; std::vector<Eigen::Matrix<float, 40, 1>> f;
    fly(law, vehicle, plan, s, std::atoi(argv[2]), [&](double, const Plant& p, const Thrusts&, const Sight&) {
      t.push_back({p.tension(0), p.tension(1), p.tension(2), p.tension(3)}); f.push_back(law.f()); });
    for (int j = 0; j < 10; ++j) {
      double e = 0, n = 0, v = 0; const size_t d = 4 * koopman::Horizon::kAt[j];
      for (size_t k = 0; k + d < t.size(); ++k) { e += (f[k].segment<4>(4 * j).cast<double>() - t[k + d]).squaredNorm(); v += (t[k] - t[k + d]).squaredNorm(); n += 4; }
      std::printf("%zu ms: foreseen %.2f N rms off, unchanged %.2f\n", d, std::sqrt(e / n), std::sqrt(v / n));
    }
    for (size_t k = 100; k < 5000; k += 400) std::printf("%zu now %.1f %.1f %.1f %.1f | 0: %.1f %.1f %.1f %.1f | 108ms %.1f %.1f %.1f %.1f true %.1f %.1f %.1f %.1f| 420 ms %.1f %.1f %.1f %.1f true %.1f %.1f %.1f %.1f\n", k, t[k][0], t[k][1], t[k][2], t[k][3], f[k][0], f[k][1], f[k][2], f[k][3], f[k][20], f[k][21], f[k][22], f[k][23], t[k+108][0], t[k+108][1], t[k+108][2], t[k+108][3], f[k][36], f[k][37], f[k][38], f[k][39], t[k+420][0], t[k+420][1], t[k+420][2], t[k+420][3]);
  }
}
