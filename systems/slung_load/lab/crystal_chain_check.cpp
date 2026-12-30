// Is the slope of the chain right?
#include "crystal_flight.h"
#include <cstdio>
using namespace slung_load; using namespace slung_load::lab; using namespace slung_load::lab::crystal;
struct Probe : Shaper { using Shaper::Shaper;
  void go() {
    Machine<4> m = crystal_->machine(); m.upright = std::cos(77/57.3); m.thrust_min = 12; m.above = .0872;
    wind_slow_ = Vec3(8, 3, 0); wind_ = wind_slow_;
    Chain c(m, crystal_->dials);
    std::vector<ChainKnot> knots(std::lround(plan_->duration() / 0.05) + 33);
    for (size_t k = 0; k < knots.size(); ++k) {
      const State x = plan_->state(0.05 * k); const auto back = attitude(x).conjugate(); auto& q = knots[k];
      q.load = part(x, at::position), q.turn = attitude(x).toRotationMatrix(); q.need = this->needOf(x, back); q.base = this->carried(x, back, q.need.force);
      for (int i = 0; i < 4; ++i) q.hooks.col(i) = hookOf(*v_, x, i, v_->still()).position;
      const auto o = c.crystal.look(q.base, q.need);
      if (k % 10 == 0) std::printf("%.2f stands %d J %.0f P %.0f D %.0f margin %.3f\n", 0.05*k, o.stands, o.value, o.power, o.off, o.margin);
    }
    c.start(knots);
    std::vector<Chain::Free> g;
    std::printf("J %.3f\n", c.cost(c.c, &g));
    double worst = 0;
    for (size_t j = 0; j < c.c.size(); j += 3) for (int d = 0; d < 6; ++d) { auto a = c.c, b = c.c; a[j][d] += 1e-5; b[j][d] -= 1e-5; const double s = (c.cost(a, nullptr) - c.cost(b, nullptr)) / 2e-5; worst = std::max(worst, std::abs(s - g[j][d]) / (1e-3 + std::abs(s))); }
    std::printf("slope off by %.1e\n", worst);
    const auto t = std::chrono::steady_clock::now(); for (int k = 0; k < 20; ++k) c.cost(c.c, &g); std::printf("cost %.0f us\n", std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t).count() / 20);
    for (int rounds = 0; rounds < 8; ++rounds) {
    c.solve(4);
    const auto f = [&](size_t k) { Pulls p = knots[k].base; p.reshaped() += crystal_->null() * c.changeAt(k); return p; };
    for (size_t k : {size_t{0}, size_t{40}, size_t{80}, size_t{200}, knots.size() - 10, knots.size() - 1}) { const auto o = c.crystal.look(f(k), knots[k].need); std::printf("  knot %zu J %.1f (%.1f) margin %.2f cones %.0f %.0f %.0f %.0f\n", k, o.value, c.crystal.look(knots[k].base, knots[k].need).value, o.margin, cones<4>(f(k))[0], cones<4>(f(k))[1], cones<4>(f(k))[2], cones<4>(f(k))[3]); }
    std::printf("J %.3f -> %.3f\n", c.before, c.after);
    c.cost(c.c, &g);
    double w = 0; int at = 0;
    for (size_t j = 0; j < c.c.size(); ++j) for (int d = 0; d < 6; ++d) { auto a = c.c, b = c.c; a[j][d] += 1e-5; b[j][d] -= 1e-5; const double s = (c.cost(a, nullptr) - c.cost(b, nullptr)) / 2e-5; if (std::abs(s - g[j][d]) > w) w = std::abs(s - g[j][d]), at = j; }
    std::printf("slope off by %.1e at %d of %zu, norm of slope %.2e\n", w, at, c.c.size(), [&] { double n = 0; for (size_t j = 3; j < c.c.size(); ++j) n += g[j].squaredNorm(); return std::sqrt(n); }());
    }
    std::printf("J %.2f -> %.2f, %d rounds, %.0f ms\n", c.before, c.after, c.rounds, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count());
  }
};
int main(int argc, char** argv) { const Vehicle v = Vehicle::load(VEHICLE_FILE); Probe p(How::keep); p.begin(v, Plan::load(argv[1]), 0); p.go(); }
