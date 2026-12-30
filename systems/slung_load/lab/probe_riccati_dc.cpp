// Where the load ends in a hover when something is off that the law knows of: in the model, without noise.
#include "riccati_design.h"
#include "bench.h"
using namespace slung_load; using namespace slung_load::lab; using namespace slung_load::lab::riccati;
int main()
{
  const Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  const Design d(vehicle, planOf(vehicle, "hover"));
  const Knot& w = d.knot(0);
  const Gain& g = d.gain(0);
  std::printf("tensions 1 s on, for 1 N more wanted of cable 0..3 (rows: cables)\n");
  for (int i = 0; i < 4; ++i) { for (int j = 0; j < 4; ++j) std::printf(" %.3f", d.outlookAt(0).d(28 + i, kP + j)); std::printf("   planned %.2f\n", d.outlookAt(0).planned[28 + i]); }
  const Params size = (Params() << 0.05, 2, 2, 2, 0.5, 0.5, 0.5, 0.0003, 0.01, 0.01, 0.01, 0.01, Params::Constant(0.4).tail<12>()).finished();
  for (int j = 0; j < kP; ++j) {
    const Params p = size[j] * Params::Unit(j);
    for (int known = 1; known >= 0; --known) {
      World x = w.x; double most = 0;
      for (int k = 0; k < 20000; ++k) {
        const Commands u = w.u - g.x.cast<double>() * errorOf(x, w.x) - known * (g.d.leftCols<kP>().cast<double>() * p);
        x = d.model().step(x, u, unknownOf(p), 0.001);
        most = std::max(most, (x.load.p - w.x.load.p).norm());
      }
      const Vec3 e = 1e3 * (x.load.p - w.x.load.p);
      std::printf("%2d %s: end (%.2f %.2f %.2f) mm, most %.2f mm, yaw %.2f deg   ", j, known ? "known" : "unknown", e.x(), e.y(), e.z(), 1e3 * most, 57.3 * rotationVector(x.load.q).z());
    }
    std::printf("\n");
  }
}
