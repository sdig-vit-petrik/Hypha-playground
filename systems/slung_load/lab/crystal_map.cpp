/// Which formations there are, static: all minima over the load's mass, and what is found when mass or wind go up and down slowly.
///   crystal_map minima|sweep|wind|flow N [price=1] [barrier=0.3]     CSV to stdout
#include "crystal.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <random>
#include <vector>

using namespace slung_load::lab::crystal;

namespace {

double env(const char* name, double otherwise) { const char* v = std::getenv(name); return v ? std::atof(v) : otherwise; }

Need needOf(double mass, double wind = env("WIND", 9), double heave = env("HEAVE", 3.5))
{
  Need n;
  n.force = {0, 0, mass * 9.81};
  n.unknown = anySide(wind, heave, mass * 9.81);
  return n;
}

template<int N>
struct Found
{
  double                        value;
  typename Crystal<N>::Pulls    f;
  typename Crystal<N>::Look     look;
  double                        curve;
  int                           times{1};
};

template<int N>
void line(const char* tag, double x, const Found<N>& s, int rank, double share)
{
  std::vector<std::pair<double, double>> c;
  const auto angles = cones<N>(s.f);
  for (int i = 0; i < N; ++i) c.push_back({angles[i], s.look.tension[i]});
  std::sort(c.begin(), c.end());
  std::printf("%s,%d,%.3f,%d,%.3f,%.4f,%.4f,%.4f,%.4f,%.4e", tag, N, x, rank, share, s.look.value, s.look.power, s.look.off, s.look.margin, s.curve);
  for (auto& a : c) std::printf(",%.2f", a.first);
  for (int i = N; i < 6; ++i) std::printf(",");
  for (auto& a : c) std::printf(",%.2f", a.second);
  for (int i = N; i < 6; ++i) std::printf(",");
  // the order: how much the pulls and the lean differ between neighbours
  std::printf(",%.4f\n", (angles.array() - angles.mean()).matrix().norm() / std::sqrt(double(N)));
}

template<int N>
std::vector<Found<N>> minima(const Crystal<N>& c, const Need& need, int starts, std::mt19937& rng)
{
  std::normal_distribution<double>  gauss;
  std::uniform_real_distribution<double> angle(0.15, 1.4), loud(0.0, 1.5);
  std::vector<Found<N>> all;
  for (int k = 0; k < starts; ++k) {
    typename Crystal<N>::Pulls f;
    for (int tries = 0; tries < 200; ++tries) {
      f = c.cone(angle(rng), need.force);
      const double by = loud(rng) * need.force.z() / N;
      for (double& v : f.reshaped()) v += by * gauss(rng);
      f = c.balance(f, need.force);
      if (c.look(f, need).stands) break;
    }
    const auto s = c.settle(f, need, 400, 0.25 * need.force.z());
    if (!s.look.stands || s.slope > 1e-4 || s.look.margin < 0) continue;
    // what can be reached without cables going through each other: all still in their order around the load
    double turn = 0, before = 0;
    bool   ordered = true;
    for (int i = 0; i <= N; ++i) {
      const auto side = [&](int j) { return std::atan2(f(1, j % N), f(0, j % N)); };
      if (std::hypot(f(0, i % N), f(1, i % N)) < 0.02 * f.col(i % N).norm()) continue;  // upright: anywhere
      const double hook = std::atan2(c.machine().hooks[i % N].y(), c.machine().hooks[i % N].x());
      ordered = ordered && std::abs(std::remainder(side(i) - hook, 2 * M_PI)) < 1.6;
    }
    for (int i = 0; i < N; ++i) {
      for (int j = i + 1; j < N; ++j) {  // the lines have not passed through each other above the load, seen from the upright ring
        const Vec3 h = c.machine().hooks[i] - c.machine().hooks[j];
        const auto out = [&](int k) { return Vec3(c.machine().hooks[k].x(), c.machine().hooks[k].y(), 0.3); };
        const Vec3 now = f.col(i).normalized() - f.col(j).normalized(), was = out(i) - out(j);
        ordered = ordered && (now.head<2>().dot(h.head<2>()) > -0.13 * h.norm() * 1.0 || now.head<2>().dot(was.head<2>()) > 0);
      }
    }
    (void)turn, (void)before;
    if (!ordered) continue;
    bool known = false;
    for (auto& a : all) {
      if (std::abs(a.value - s.look.value) < 1e-3) {
        ++a.times, known = true;
        break;
      }
    }
    if (!known) all.push_back({s.look.value, f, s.look, s.curve});
  }
  std::sort(all.begin(), all.end(), [](auto& a, auto& b) { return a.value < b.value; });
  return all;
}

/// The best cone, all cables alike: only the angle is free.
template<int N>
Found<N> bestCone(const Crystal<N>& c, const Need& need)
{
  Found<N> best{1e99, {}, {}, 0};
  for (double a = 5; a < 85; a += 0.05) {
    const auto f = c.cone(a * M_PI / 180, need.force);
    const auto o = c.look(f, need);
    if (o.value < best.value) best = {o.value, f, o, 0};
  }
  auto f = best.f;
  best.curve = c.newton(f, need).curve;
  return best;
}

template<int N>
int run(const char* what, const Dials& dials)
{
  if (!std::strcmp(what, "show")) {
    const Crystal<N> c(Machine<N>::ring(), dials);
    std::mt19937     rng(7);
    for (auto& a : minima(c, needOf(std::atof(std::getenv("LOAD"))), 300, rng)) {
      const Mat6 K = a.look.give.inverse();
      const Eigen::SelfAdjointEigenSolver<Mat3> e(Mat3(K.topLeftCorner<3, 3>()));
      std::printf("J %.3f found %d curve %.3e  stiffness %.1f %.1f %.1f\n", a.value, a.times, a.curve, e.eigenvalues()[0], e.eigenvalues()[1], e.eigenvalues()[2]);
      for (int i = 0; i < N; ++i) {
        const Vec3 f = a.f.col(i);
        std::printf("   T %6.2f cone %5.1f aside %6.1f\n", f.norm(), std::acos(f.z() / f.norm()) * 57.2958, std::remainder((std::atan2(f.y(), f.x()) - std::atan2(c.machine().hooks[i].y(), c.machine().hooks[i].x())) * 57.2958, 360.0));
      }
    }
    return 0;
  }
  const Crystal<N> c(Machine<N>::ring(), dials);
  std::mt19937     rng(7);
  std::normal_distribution<double> gauss;
  if (!std::strcmp(what, "pass")) {
    // the kite followed down in mass until it is gone, the cone beside it, and the pass between them
    if constexpr (N == 4) {
      const Crystal<N> c(Machine<N>::ring(), dials);
      std::mt19937     rng(7);
      Need             need = needOf(6);
      typename Crystal<N>::Pulls kite;
      for (auto& a : minima(c, need, 300, rng)) {
        if ((cones<N>(a.f).array() - cones<N>(a.f).mean()).abs().maxCoeff() > 10) { kite = a.f; break; }
      }
      std::printf("mass,kite,cone,pass,curve_kite,curve_cone,curve_pass,downs,c1,c2,c3,c4,t1,t2,t3,t4\n");
      const auto top = kite;
      for (const bool up : {false, true}) {
        kite = top;
        for (double m = up ? 6.05 : 6; up ? m < 10 : m > 0.8; m += up ? 0.05 : -0.05) {
          need = needOf(m);
          kite = c.balance(kite, need.force);
          const auto k = c.settle(kite, need, 300, 1.0);
          auto       cone = bestCone(c, need).f;
          const auto o = c.settle(cone, need, 300, 1.0);
          if ((cones<N>(kite).array() - cones<N>(kite).mean()).abs().maxCoeff() < 3) { std::printf("# kite gone at %.2f\n", m); break; }
          double least = 1e99, curve = 0; int downs = 0;
          for (double part = 0.05; part < 0.97; part += 0.05) {
            auto f = typename Crystal<N>::Pulls(part * kite + (1 - part) * cone);
            const auto p = c.pass(f, need);
            if (p.look.stands && p.slope < 1e-5 && c.downs == 1 && p.look.value > std::max(o.look.value, k.look.value) + 1e-6 && p.look.value < least) least = p.look.value, curve = p.curve, downs = c.downs;
          }
          const auto a = cones<N>(kite);
          std::printf("%.2f,%.4f,%.4f,%.4f,%.4e,%.4e,%.4e,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n", m, k.look.value, o.look.value, least, k.curve, o.curve, curve, downs, a[0], a[1], a[2], a[3], k.look.tension[0], k.look.tension[1], k.look.tension[2], k.look.tension[3]);
        }
      }
    }
    return 0;
  }
  if (!std::strcmp(what, "mode")) {
    // the best cone, and the direction in which J curves least there, for some radii of the hooks
    for (double radius : {0.03, 0.15, 0.2828, 0.5}) {
      for (double m : {1.5, 2.0, 4.0, 8.0}) {
        const Crystal<N> c(Machine<N>::ring(radius), dials);
        const Need need = needOf(m);
        auto cone = bestCone(c, need).f;
        const double value = c.look(cone, need).value, angle = cones<N>(cone)[0];
        auto f = cone;
        c.newton(f, need);
        const auto before = cone;
        // J along each harmonic would be long: the eigenvector itself, as pull along, outwards and around
        auto g = cone; c.pass(g, need, 1);
        std::printf("n %d radius %.2f mass %.1f cone %.1f J %.1f downs %d  ", N, radius, m, angle, value, c.downs);
        const auto way = c.way;
        for (int i = 0; i < N; ++i) {
          const Vec3 u = before.col(i).normalized(), side = Vec3::UnitZ().cross(u).normalized(), out = side.cross(u);
          const Vec3 w = way.template segment<3>(3 * i);
          std::printf(" [%.2f %.2f %.2f]", w.dot(u), w.dot(out), w.dot(side));
        }
        std::printf("\n");
      }
    }
    return 0;
  }
  std::printf("what,n,x,rank,share,value,power,off,margin,curve,c1,c2,c3,c4,c5,c6,t1,t2,t3,t4,t5,t6,order\n");
  if (!std::strcmp(what, "minima")) {
    for (double m : {0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5, 2.75, 3.0, 3.25, 3.5, 3.75, 4.0, 4.5, 5.0, 6.0, 7.0, 8.0}) {
      const Need need = needOf(m);
      const int  starts = 400;
      auto       all = minima(c, need, starts, rng);
      for (size_t k = 0; k < std::min<size_t>(all.size(), 8); ++k) line("minimum", m, all[k], k, all[k].times / double(starts));
      line("cone", m, bestCone(c, need), 0, 0);
    }
  } else {
    // slowly up and down, a few steps of the optimiser at each value, and a little shaking
    const bool mass = !std::strcmp(what, "sweep");
    const double least = mass ? (std::getenv("LEAST") ? std::atof(std::getenv("LEAST")) : 1.4) : 2, most = mass ? 10 : 16, load = mass ? 0 : std::atof(std::getenv("LOAD") ? std::getenv("LOAD") : "2");
    for (const bool up : {true, false}) {
      const double from = up ? least : most;
      auto start = minima(c, mass ? needOf(from) : needOf(load, from), 200, rng);
      if (start.empty()) { std::fprintf(stderr, "no start at %g\n", from); return 1; }
      auto f = start[0].f;
      const int steps = 860;
      for (int k = 0; k <= steps; ++k) {
        const double x = from + (most - least) * (up ? 1 : -1) * k / steps;
        const Need   need = mass ? needOf(x) : needOf(load, x);
        f = c.balance(f, need.force);
        typename Crystal<N>::Pulls shake;
        for (double& v : shake.reshaped()) v = 0.01 * gauss(rng);
        f += c.inner(shake);
        const auto s = c.settle(f, need, 60, 1.0);
        if (!s.look.stands) { std::printf("fell at %g\n", x); break; }
        line(up ? "up" : "down", x, Found<N>{s.look.value, f, s.look, s.curve}, 0, 0);
      }
    }
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv)
{
  Dials dials;
  dials.edge = env("EDGE", dials.edge);
  const int n = argc > 2 ? std::atoi(argv[2]) : 4;
  if (argc > 3) dials.price = std::atof(argv[3]);
  if (argc > 4) dials.barrier = std::atof(argv[4]);
  switch (n) {
  case 3: return run<3>(argv[1], dials);
  case 5: return run<5>(argv[1], dials);
  case 6: return run<6>(argv[1], dials);
  default: return run<4>(argv[1], dials);
  }
}
