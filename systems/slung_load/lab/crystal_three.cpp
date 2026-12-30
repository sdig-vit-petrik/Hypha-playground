// After a cut: from the cone of four to the best three
#include "crystal_lean.h"
#include <cstdio>
#include <chrono>
using namespace slung_load::lab::crystal;
int main()
{
  for (double cone : {0.5, 1.0}) {
    Crystal<4> four(Machine<4>::ring());
    Need need;
    need.unknown = anySide(6, 3.5, 19.62);
    const auto f = four.cone(cone, need.force);
    auto three = without(four.machine(), 3);
    three.above = 0.2;
    Leaning<3> l(three, {});
    for (int i = 0; i < 3; ++i) l.f.col(i) = f.col(i);
    double v = 0;
    const auto t = std::chrono::steady_clock::now();
    int k = 0;
    for (; k < 100; ++k) {
      const double now = l.step(need, 1.0, 2.0);
      if (k < 6 || k % 10 == 0) std::printf("%d J %.3f lean %.2f %.2f deg cones %.1f %.1f %.1f T %.1f %.1f %.1f\n", k, now, l.lean.x() * 57.3, l.lean.y() * 57.3, cones<3>(l.world())[0], cones<3>(l.world())[1], cones<3>(l.world())[2], l.f.col(0).norm(), l.f.col(1).norm(), l.f.col(2).norm());
      if (k > 0 && std::abs(now - v) < 1e-9) break;
      v = now;
    }
    std::printf("%d steps, %.1f us each\n", k, std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t).count() / k);
  }
}
