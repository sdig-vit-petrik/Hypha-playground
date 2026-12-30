// Margins of the gain, frozen at some times of the loop: disk margins at each command (the others closed) and at all commands at once, for the
// cables that the gain is made for and for others, and for commands that come late. State feedback: neither the filter nor the prediction is in it.
#include "riccati_design.h"
#include "bench.h"
#include <Eigen/LU>
#include <Eigen/SVD>
#include <Eigen/Eigenvalues>
#include <complex>
using namespace slung_load; using namespace slung_load::lab; using namespace slung_load::lab::riccati;
using Matrix = Eigen::MatrixXd; using Complex = std::complex<double>; using ComplexMatrix = Eigen::MatrixXcd;
int main()
{
  const Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  const Design  d(vehicle, planOf(vehicle, "loop"));
  constexpr double dt = 0.001;
  std::printf("%5s %6s %5s | %s\n", "t s", "N/m", "late", "spectral radius -> slowest 1/s | worst disk margin of one loop (command) = gain x/÷, phase deg | of all twelve at once");
  for (double t : {0.0, 4.0, 5.0, 6.0, 6.5, 7.4}) {
    for (const auto& [stiffness, late] : std::vector<std::pair<double, int>>{{500, 0}, {720, 0}, {1000, 0}, {7200, 0}, {720, 2}, {720, 5}, {720, 10}, {7200, 2}}) {
      Unknown real; real.soft = 1 / stiffness - 1 / kStiffness;
      const Knot at = d.at(t);
      // the cables pull as in the plan, whatever their stiffness
      for (int i = 0; i < 4; ++i) { const double pull = d.model().pull(at.x.load, at.x.uav[i], i, d.base(), false).tension; real.longer[i] = -pull * real.soft; }
      Matrix a(kX, kX), b(kX, kU);
      const World after = d.model().step(at.x, at.u, real, dt, 4, false);
      for (int j = 0; j < kX; ++j) a.col(j) = (errorOf(d.model().step(moved(at.x, 1e-5 * Error::Unit(j)), at.u, real, dt, 4, false), after) - errorOf(d.model().step(moved(at.x, -1e-5 * Error::Unit(j)), at.u, real, dt, 4, false), after)) / 2e-5;
      for (int j = 0; j < kU; ++j) b.col(j) = (errorOf(d.model().step(at.x, at.u + 1e-5 * Commands::Unit(j), real, dt, 4, false), after) - errorOf(d.model().step(at.x, at.u - 1e-5 * Commands::Unit(j), real, dt, 4, false), after)) / 2e-5;
      const Matrix k = d.gainAt(t).x.cast<double>();
      // closed loop with the delay as states
      const int n = kX + late * kU;
      Matrix all = Matrix::Zero(n, n);
      all.topLeftCorner(kX, kX) = a;
      if (late == 0) all -= b * k;
      else { all.block(0, kX, kX, kU) = b; for (int j = 0; j + 1 < late; ++j) all.block(kX + j * kU, kX + (j + 1) * kU, kU, kU).setIdentity(); all.block(kX + (late - 1) * kU, 0, kU, kX) = -k; }
      const double radius = all.eigenvalues().cwiseAbs().maxCoeff();
      double one = 0, every = 0; int which = 0;
      for (double f = 0.05; f < 480; f *= 1.06) {
        const Complex z = std::polar(1.0, 2 * std::numbers::pi * f * dt);
        const ComplexMatrix inverse = (z * ComplexMatrix::Identity(kX, kX) - a.cast<Complex>()).partialPivLu().solve(b.cast<Complex>());
        ComplexMatrix l = std::pow(z, -late) * k.cast<Complex>() * inverse;
        for (int r = 0; r < kU; ++r) for (int c = 0; c < kU; ++c) l(r, c) *= (c % 3 ? 1.0 : 8.0) / (r % 3 ? 1.0 : 8.0);  // 8 N count as much as 1 N m, as in the weights
        const ComplexMatrix s = (ComplexMatrix::Identity(kU, kU) + l).partialPivLu().inverse(), st = 2.0 * s - ComplexMatrix::Identity(kU, kU);  // S - T
        every = std::max(every, Eigen::JacobiSVD<ComplexMatrix>(st).singularValues()[0]);
        for (int j = 0; j < kU; ++j) if (std::abs(st(j, j)) > one) one = std::abs(st(j, j)), which = j;
      }
      const auto say = [](double worst) { const double al = std::min(1.999, 2 / worst); std::printf(" alpha %.2f = x%.2f, %.0f deg", al, (2 + al) / (2 - al), 2 * std::atan(al / 2) * 57.3); };
      std::printf("%5.1f %6.0f %5d | %8.5f %7.2f |", t, stiffness, late, radius, std::log(radius) / dt);
      say(one); std::printf(" (%d) |", which); say(every); std::printf("\n");
    }
  }
}
