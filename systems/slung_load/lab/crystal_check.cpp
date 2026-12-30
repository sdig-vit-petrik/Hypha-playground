// Is the gradient right, how long does a step take, and which formations are there?
#include "crystal.h"
#include <chrono>
#include <cstdio>
#include <random>
using namespace slung_load::lab::crystal;
int main()
{
  using C = Crystal<4>;
  C c(Machine<4>::ring());
  Need need;
  need.unknown = anySide(9, 3.5, 19.62);
  std::mt19937 rng(1);
  std::normal_distribution<double> gauss;
  double worst = 0;
  for (int k = 0; k < 200; ++k) {
    C::Pulls f = c.cone(0.9, need.force);
    for (double& v : f.reshaped()) v += 0.7 * gauss(rng);
    f = c.balance(f, need.force);
    C::Pulls g, d;
    const auto o = c.look(f, need, &g);
    if (!o.stands) continue;
    for (int j = 0; j < 12; ++j) {
      C::Pulls a = f, b = f;
      a.reshaped()[j] += 1e-5, b.reshaped()[j] -= 1e-5;
      d.reshaped()[j] = (c.look(a, need).value - c.look(b, need).value) / 2e-5;
    }
    worst = std::max(worst, (d - g).norm() / g.norm());
  }
  std::printf("gradient off by %.1e\n", worst);
  C::Pulls f = c.cone(0.5, need.force), g;
  for (int k = 0; k < 30; ++k) {
    const auto s = c.newton(f, need, 4);
    std::printf("%d J %.4f P %.2f D %.2f margin %.3f slope %.1e curve %.2e moved %.2e cones", k, s.look.value, s.look.power, s.look.off, s.look.margin, s.slope, s.curve, s.moved);
    for (double a : cones<4>(f)) std::printf(" %.2f", a);
    std::printf("\n");
    if (s.moved < 1e-7) break;
  }
  const auto time = [](const char* name, auto&& what) {
    double best = 1e9;
    for (int r = 0; r < 50; ++r) {
      const auto t = std::chrono::steady_clock::now();
      for (int k = 0; k < 200; ++k) what();
      best = std::min(best, std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t).count() / 200);
    }
    std::printf("%s %.2f us\n", name, best);
  };
  volatile double sink = 0;
  time("value", [&] { sink = sink + c.look(f, need).value; });
  time("gradient", [&] { sink = sink + c.look(f, need, &g).value + g(0, 0); });
  f = c.cone(0.8, need.force);
  time("newton", [&] { C::Pulls x = f; sink = sink + c.newton(x, need, 4).look.value; });
}
