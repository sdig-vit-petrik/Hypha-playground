/// The two laws in closed form against the static model: the angle of the cone, and the stiffness as the cube root of what disturbs.
#include "crystal.h"
#include <cstdio>
#include <random>
using namespace slung_load::lab::crystal;
namespace {
Mat3 power(const Mat3& s, double by)
{
  const Eigen::SelfAdjointEigenSolver<Mat3> e(s);
  return e.eigenvectors() * e.eigenvalues().array().pow(by).matrix().asDiagonal() * e.eigenvectors().transpose();
}
/// d/dt [ 3/4 P0 e^2 t + price (S (1 + 1/t)^2 + V (1 + t)^2) ] = 0, by halving
double formula(int n, double mass, double side, double heave, double price)
{
  const double M = 4, g = 9.81, k = 750.0 * 32 / 782, e = mass / (n * M + mass);
  const double P0 = n * std::pow((M + mass / n) * g, 1.5) / std::sqrt(2 * 1.225 * 0.35);
  const double S = 1e4 * std::pow(2 * side / (n * k), 2), V = 1e4 * std::pow(heave / (n * k), 2);
  double low = 1e-4, high = 1e4;
  for (int j = 0; j < 200; ++j) {
    const double t = std::sqrt(low * high);
    (0.75 * P0 * e * e - 2 * price * S * (1 + 1 / t) / (t * t) + 2 * price * V * (1 + t) > 0 ? high : low) = t;
  }
  return std::atan(std::sqrt(low)) * 57.29578;
}
template<int N>
double best(double mass, double side, double heave, double price, bool all)
{
  Dials d;
  d.price = price;
  if (!all) d.barrier = d.solid = 0;
  Crystal<N> c(Machine<N>::ring(), d);
  Need n;
  n.force = {0, 0, mass * 9.81};
  const double off = all ? 0.0289 * mass * 9.81 : 0;
  n.unknown = Vec3(side * side / 2, side * side / 2, heave * heave + off * off).asDiagonal();
  if (!all) n.lever = 0, n.place = 0, n.length = 0;
  double at = 0, least = 1e99;
  for (double a = 3; a < 87; a += 0.02) {
    const auto o = c.look(c.cone(a / 57.29578, n.force), n);
    if (o.value < least) least = o.value, at = a;
  }
  return at;
}
}
int main()
{
  std::printf("what,n,mass,wind,heave,price,formula,model,model_all\n");
  const auto line = [](const char* what, int n, double m, double w, double h, double p) {
    const double side = 0.5 * 1.225 * 0.1 * w * w;
    const auto b = [&](bool all) { return n == 3 ? best<3>(m, side, h, p, all) : n == 5 ? best<5>(m, side, h, p, all) : n == 6 ? best<6>(m, side, h, p, all) : best<4>(m, side, h, p, all); };
    std::printf("%s,%d,%g,%g,%g,%g,%.2f,%.2f,%.2f\n", what, n, m, w, h, p, formula(n, m, side, h, p), b(false), b(true));
  };
  for (double w : {2., 3., 4., 5., 6., 7., 8., 9., 10., 12., 14., 16.}) line("wind", 4, 2, w, 0, 1);
  for (double w : {2., 3., 4., 5., 6., 7., 8., 9., 10., 12., 14., 16.}) line("wind+heave", 4, 2, w, 3.5, 1);
  for (double p : {.01, .1, .3, 1., 3., 10., 100.}) line("price", 4, 2, 9, 0, p);
  for (double p : {.01, .1, .3, 1., 3., 10., 100., 1000.}) line("price+heave", 4, 2, 9, 3.5, p);
  for (double m : {0.5, 1., 2., 3., 4., 6., 8., 10.}) line("mass", 4, m, 9, 0, 1);
  for (double m : {0.5, 1., 2., 3., 4., 6., 8., 10.}) line("mass+heave", 4, m, 9, 3.5, 1);
  for (int n : {3, 4, 5, 6}) line("number", n, 2, 9, 0, 1), line("number+heave", n, 2, 9, 3.5, 1);

  // cube root: deviation alone counts, a point load; the disturbance has any shape
  std::printf("# cube root: s = covariance's axes (N^2), what K should be over its trace, what it is\n");
  std::mt19937 rng(5);
  std::uniform_real_distribution<double> u(0, 1);
  double worst = 0, sum = 0;
  int count = 0;
  for (int k = 0; k < 40; ++k) {
    auto m = Machine<4>::ring(0.03, 0.005);
    m.gyration = {1e-6, 1e-6, 1e-6};
    Dials d;
    d.price = 300, d.sigmas = 0, d.crossing = false, d.barrier = 0.01, d.solid = 0.01;
    m.apart = 0.0;
    Crystal<4> c(m, d);
    Need n;
    n.lever = 0, n.place = 0, n.length = 0;
    const Vec3 axes(1 + 60 * u(rng) * u(rng), 1 + 60 * u(rng) * u(rng), 1 + 30 * u(rng) * u(rng));
    const double turn = 3.14 * u(rng);
    const Mat3 R = Eigen::AngleAxisd(turn, Vec3::UnitZ()).toRotationMatrix();
    n.unknown = R * axes.asDiagonal() * R.transpose();
    double least = 1e99;
    Mat3 K;
    for (int s = 0; s < 30; ++s) {
      auto f = c.cone(0.4 + 0.8 * u(rng), n.force);
      for (double& v : f.reshaped()) v += 6 * (u(rng) - 0.5);
      f = c.balance(f, n.force);
      const auto o = c.settle(f, n, 300, 2);
      if (o.look.stands && o.look.value < least) least = o.look.value, K = o.look.give.topLeftCorner<3, 3>().inverse();
    }
    Mat3 want = power(n.unknown, 1. / 3);
    want /= want.trace(), K /= K.trace();
    const double off = (K - want).norm() / want.norm();
    worst = std::max(worst, off), sum += off, ++count;
    for (int a = 0; a < 3; ++a) std::printf("cube,4,2,0,0,300,%.4f,%.4f,%d\n", (R.transpose() * want * R)(a, a), (R.transpose() * K * R)(a, a), a);
    if (k < 6) std::printf("# %.1f %.1f %.1f | %.3f %.3f %.3f | %.3f %.3f %.3f\n", axes[0], axes[1], axes[2], (R.transpose() * want * R)(0, 0), (R.transpose() * want * R)(1, 1), (R.transpose() * want * R)(2, 2), (R.transpose() * K * R)(0, 0), (R.transpose() * K * R)(1, 1), (R.transpose() * K * R)(2, 2));
  }
  std::printf("# off by %.3f in the mean, %.3f at worst, of %d\n", sum / count, worst, count);
}
