// What the design makes of a plan: how far its motion is from the plan, what it asks of the rotors, how stable the loop is.
#include "riccati_design.h"
#include "bench.h"
#include <chrono>
#include <Eigen/Eigenvalues>
using namespace slung_load; using namespace slung_load::lab; using namespace slung_load::lab::riccati;
int main(int argc, char** argv)
{
  const Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  const Plan plan = planOf(vehicle, argc > 1 ? argv[1] : "loop");
  for (int it : {0, 1, 2, 3, 4, 6}) {
    const auto t0 = std::chrono::steady_clock::now();
    const Design d(vehicle, plan, {}, it);
    const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    double rms = 0, most = 0, tmin = 1e9, tilt = 0, thr = 0, tq = 0, uav = 0, gap = 0, thmin = 1e9;
    for (size_t k = 0; k < d.size(); ++k) {
      const World& x = d.knot(k).x;
      const double e = (x.load.p - d.wanted(k).x.load.p).norm();
      rms += e * e; most = std::max(most, e);
      for (int i = 0; i < 4; ++i) {
        tmin = std::min(tmin, d.model().pull(x.load, x.uav[i], i, {}).tension);
        tilt = std::max(tilt, std::acos((x.uav[i].q * Vec3::UnitZ()).z()) * 57.3);
        thr = std::max(thr, d.knot(k).u[3 * i]); thmin = std::min(thmin, d.knot(k).u[3 * i]);
        tq = std::max(tq, d.knot(k).u.segment<2>(3 * i + 1).norm());
        uav = std::max(uav, (x.uav[i].p - d.wanted(k).x.uav[i].p).norm());
      }
      if (k + 1 < d.size()) gap = std::max(gap, errorOf(d.model().step(x, d.knot(k).u, {}, Design::kStep, Design::kInner, false), d.knot(k + 1).x).norm());
    }
    std::printf("%d iterations %.1f s: load rms %.3f max %.3f cm, uav max %.1f cm, T min %.2f, tilt %.1f, thrust %.1f..%.1f, torque %.2f, gap %.2g\n", it, s,
                100 * std::sqrt(rms / d.size()), 100 * most, 100 * uav, tmin, tilt, thmin, thr, tq, gap);
    if (it == 4) {
      const auto sl = d.slopes(d.knot(d.size() - 1));
      const Eigen::MatrixXd a = sl.x - sl.u * d.gain(d.size() - 1).x.cast<double>();
      Eigen::VectorXcd l = a.eigenvalues();
      std::vector<std::complex<double>> v(l.data(), l.data() + l.size());
      std::ranges::sort(v, [](auto p, auto q) { return std::abs(p) > std::abs(q); });
      for (int j = 0; j < 24; ++j) { const auto c = std::log(v[j]) / Design::kStep; std::printf(" (%.2f %.2f)", c.real(), c.imag()); }
      std::printf("\n");
      const auto& K = d.gain(d.size() - 1);
      std::printf("K row thrust0:\n"); 
      for (int j = 0; j < kX; ++j) std::printf("%.2f%s", K.x(0, j), j % 13 == 11 ? "\n" : " ");
      std::printf("\nK row torque y0:\n"); 
      for (int j = 0; j < kX; ++j) std::printf("%.2f%s", K.x(2, j), j % 13 == 11 ? "\n" : " ");
      std::printf("\n");
    }
  }
}
