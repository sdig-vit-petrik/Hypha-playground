/// What can be said for certain about the gains of `whole`, about one plan:   whole_proof [whole|cut0..3|dead0..3] [STIFFNESS] [MASS_OFF]
///
/// The closed loop is linear along the plan, e+ = F(t) e + G(t) w. From its transition matrix Phi(t, s) come
///   1. how large any error of size one (each part in the units of the weights) can still be after some time, over all times of the plan at which it may begin;
///   2. a function V = e' M(t) e with F' M+ F <= r^2 M, r < 1, and how far its ellipsoids are from the units (the worst detour of an error);
///   3. a tube: with every disturbance anywhere within its bound, at every step anew, how far the load, a tilt and a pull can get. That is the sum of the absolute values of the
///      response, which is reached by the worst sequence, so it is the least bound there is for such disturbances.
/// Beside it the eigenvalue of the frozen loop, which decides nothing. The estimate's error is a disturbance here; its size is what the flights show.
/// Lastly the model itself, not linear and with cables that can go slack, from random starts and under random disturbances of the same bounds: does it stay in the tube?
#include "bench.h"
#include "whole.h"

#include <Eigen/Eigenvalues>
#include <Eigen/SVD>

#include <iostream>

using namespace slung_load;
using namespace slung_load::lab;
using namespace slung_load::whole;

/// Set from outside: WHOLE_name=value.
static double knob(const char* name, double value)
{
  const char* text = std::getenv((std::string("WHOLE_") + name).c_str());
  return text ? std::atof(text) : value;
}

using Square = Eigen::Matrix<double, kX, kX>;
constexpr int kW = 3 + 12 + kX;  // on the load and on each aircraft, N; and the error of the estimate
using In = Eigen::Matrix<double, kX, kW>;

int main(int argc, char** argv)
{
  const std::string which = argc > 1 ? argv[1] : "whole";
  const double      stiffness = argc > 2 ? std::atof(argv[2]) : kStiffness, heavier = argc > 3 ? std::atof(argv[3]) : 0.0;
  const Vehicle     vehicle = Vehicle::load(VEHICLE_FILE);
  const Plan        plan = planOf(vehicle, "loop");
  const auto        designs = designsFor(vehicle, plan);
  const auto&       design =
    dynamic_cast<const Design&>(which == "whole" ? *designs->whole : *(which.starts_with("cut") ? designs->cut : designs->dead)[which.back() - '0']);
  const Weights     sizes;
  const size_t      n = design.size();

  Error unit;  // of each error
  unit.head<kLoad>() << Vec3::Constant(0.05), Vec3::Constant(0.3), Vec3::Constant(0.3), Vec3::Constant(2.0);
  for (int i = 0; i < 4; ++i) {
    unit.segment<kUav>(uavAt(i)) << Vec3::Constant(0.05), Vec3::Constant(0.3), 0.1, 0.1, 1.0, 1.0, 8.0, 0.5, 0.5;
  }
  Eigen::Matrix<double, kW, 1> most;  // of each disturbance
  most.head<3>().setConstant(knob("w_load", 1.0)), most.segment<12>(3).setConstant(knob("w_uav", 1.0));
  Error estimate;
  estimate.head<kLoad>() << Vec3::Constant(0.01), Vec3::Constant(0.03), Vec3::Constant(0.02), Vec3::Constant(0.05);
  for (int i = 0; i < 4; ++i) {
    estimate.segment<kUav>(uavAt(i)) << Vec3::Constant(0.01), Vec3::Constant(0.03), 0.01, 0.01, 0.02, 0.02, 0.5, 0.02, 0.02;
  }
  most.tail<kX>() = knob("w_estimate", 1.0) * estimate;

  std::vector<Square>                      loop(n);
  std::vector<In>                          in(n);
  std::vector<Eigen::Matrix<double, 4, kX>> pulls(n);
  std::vector<Unknown>                     base(n);
  double                                   frozen = -1e9, frozen_at = 0;
  for (size_t k = 0; k < n; ++k) {
    // another stiffness, another load; the cables pull as in the plan
    Unknown               d = design.base(0);
    const Eigen::Vector4d planned = tensions(design.model(), design.knot(k).x, d);
    d.soft = 1 / stiffness - 1 / kStiffness, d.mass = heavier;
    for (int i = 0; i < 4; ++i) {
      if (design.model().holds(i)) {
        d.longer[i] += (tensions(design.model(), design.knot(k).x, d)[i] - planned[i]) / stiffness;
      }
    }
    base[k] = d;
    const Slopes s = slopes(design.model(), design.knot(k), d);
    const Gain           gain = design.gainAt(static_cast<double>(k) * Design::kStep);
    const Eigen::Matrix<double, kX, kX> back = s.u * gain.x.cast<double>();
    loop[k] = s.x - back;
    in[k] << s.d.middleCols<3>(4), s.d.middleCols<12>(12), -back;
    pulls[k] = s.pull_x;
    if (k % 20 == 0) {
      const double rate = std::log(loop[k].eigenvalues().cwiseAbs().maxCoeff()) / Design::kStep;
      if (rate > frozen) frozen = rate, frozen_at = static_cast<double>(k) * Design::kStep;
    }
  }
  std::printf("%s, %.0f N/m, load %+.0f %%: %zu steps of %.0f ms\n", which.c_str(), stiffness, 100 * heavier, n, 1e3 * Design::kStep);
  std::printf("frozen: the fastest mode has %.2f 1/s at %.1f s\n", frozen, frozen_at);

  // 1. the transition matrix, in units
  const auto scaled = [&](const Square& m) { return Square(unit.cwiseInverse().asDiagonal() * m * unit.asDiagonal()); };
  const std::vector<int> later{20, 50, 100, 200, 400, 600, 1000};
  std::vector<double>    worst(later.size(), 0.0), load(later.size(), 0.0);
  double                 peak = 0, peak_from = 0, peak_after = 0;
  for (size_t from = 0; from < n; from += 40) {
    Square phi = Square::Identity();
    for (int k = 0, next = 0; k <= later.back(); ++k) {
      if (k % 10 == 0 || k == later[next]) {
        const Square m = scaled(phi);
        const double size = Eigen::SelfAdjointEigenSolver<Square>(m.transpose() * m, Eigen::EigenvaluesOnly).eigenvalues().maxCoeff();
        if (std::sqrt(size) > peak) peak = std::sqrt(size), peak_from = static_cast<double>(from) * Design::kStep, peak_after = k * Design::kStep;
        if (k == later[next]) {
          worst[next] = std::max(worst[next], std::sqrt(size));
          load[next] = std::max(load[next], (phi.topRows<3>() * unit.asDiagonal()).jacobiSvd().singularValues()[0]);
          ++next;
        }
      }
      if (k < later.back()) phi = loop[std::min(from + k, n - 1)] * phi;
    }
  }
  std::printf("transition matrix, worst over all starts: peak %.1f, %.2f s after %.2f s\n   after s ", peak, peak_after, peak_from);
  for (int k : later) std::printf("%8.2f", k * Design::kStep);
  std::printf("\n   size    ");
  for (double w : worst) std::printf("%8.3f", w);
  std::printf("\n   load, cm");
  for (double w : load) std::printf("%8.3f", 100 * w);

  // 2. V = e' M e: the sum of the squares of all that is still to come, each step counted more by 1/r^2
  double rate = 0;
  Square m;
  double low = 0, high = 0;
  for (double r = 0.9999; r > 0.98; r -= 0.0005) {  // the fastest decay for which it exists, with ellipsoids that are not too long
    m = Square(unit.cwiseAbs2().cwiseInverse().asDiagonal());
    const Square q = m;
    bool         good = true;
    for (int k = 0; k < 6000 && good; ++k) {
      const Square next = q + loop[n - 1].transpose() * m * loop[n - 1] / (r * r);
      const bool   done = (next - m).cwiseAbs().maxCoeff() < 1e-9 * next.cwiseAbs().maxCoeff();
      m = next, good = m.cwiseAbs().maxCoeff() < 1e12;
      if (done) break;
    }
    double least = 1e18, largest = 0;
    for (size_t k = n; k-- > 0 && good;) {
      m = q + loop[k].transpose() * m * loop[k] / (r * r);
      m = (0.5 * (m + m.transpose())).eval();
      if (k % 20 == 0) {
        const auto e = Eigen::SelfAdjointEigenSolver<Square>(unit.asDiagonal() * m * unit.asDiagonal(), Eigen::EigenvaluesOnly).eigenvalues();
        least = std::min(least, e.minCoeff()), largest = std::max(largest, e.maxCoeff());
        good = largest < 1e9;
      }
    }
    if (!good || largest / least > 1e6) break;
    rate = -std::log(r) / Design::kStep, low = least, high = largest;
  }
  if (rate > 0) {
    std::printf("\nV = e'M(t)e falls at least as exp(-2 * %.2f t); its ellipsoids are within a factor %.0f of the units, so |e(t)| <= %.0f exp(-%.2f t) |e(0)|\n", rate, std::sqrt(high / low), std::sqrt(high / low), rate);
  } else {
    std::printf("\nno V found that falls\n");
  }

  // 3. the tube
  constexpr int kBack = 1600;
  Vec3          tube = Vec3::Zero();
  double        tube_at = 0, radius = 0, tilt = 0, tilt_at = 0, margin = 1e9, margin_at = 0, over_tilt = 1e9;
  std::array<double, 3> share{};
  std::vector<double> radii(n, 0.0);
  for (size_t at = 0; at < n; at += 10) {
    Eigen::Matrix<double, 3 + 8 + 4, kX> c = Eigen::Matrix<double, 15, kX>::Zero();
    c.topLeftCorner<3, 3>().setIdentity();
    for (int i = 0; i < 4; ++i) c.block<2, 2>(3 + 2 * i, uavAt(i) + 6).setIdentity();
    c.bottomRows<4>() = pulls[at];
    Eigen::Matrix<double, 15, 1> sum = Eigen::Matrix<double, 15, 1>::Zero();
    std::array<Vec3, 3>          by{Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};
    for (int k = 1; k <= kBack; ++k) {  // before the plan it hovers as at its first knot
      const size_t j = at >= static_cast<size_t>(k) ? at - k : 0;
      const Eigen::Matrix<double, 15, kW> g = (c * in[j]).cwiseAbs() * most.asDiagonal();
      sum += g.rowwise().sum();
      by[0] += g.topLeftCorner<3, 3>().rowwise().sum(), by[1] += g.block<3, 12>(0, 3).rowwise().sum(), by[2] += g.topRightCorner<3, kX>().rowwise().sum();
      c = (c * loop[j]).eval();
    }
    const double off = sum.head<3>().norm();
    radii[at] = off;
    if (off > radius) radius = off, tube = sum.head<3>(), tube_at = static_cast<double>(at) * Design::kStep, share = {by[0].norm(), by[1].norm(), by[2].norm()};
    const Eigen::Vector4d planned = tensions(design.model(), design.knot(at).x, design.base(0));
    for (int i = 0; i < 4; ++i) {
      const double lean = 57.3 * std::acos(std::clamp((design.knot(at).x.uav[i].q * Vec3::UnitZ()).z(), -1.0, 1.0)) + 57.3 * sum.segment<2>(3 + 2 * i).norm();
      const double upright = 57.3 * std::acos(std::clamp((design.knot(at).x.uav[i].q * Vec3::UnitZ()).z(), -1.0, 1.0));
      over_tilt = std::min(over_tilt, (90 - upright) / (lean - upright));
      if (lean > tilt) tilt = lean, tilt_at = static_cast<double>(at) * Design::kStep;
      if (design.model().holds(i)) {
        if (planned[i] / sum[11 + i] < margin) margin = planned[i] / sum[11 + i], margin_at = static_cast<double>(at) * Design::kStep;
      }
    }
  }
  std::printf("tube, disturbances of %.1f N on each axis of the load, %.1f N of each aircraft, and an estimate off by 1 cm, 3 cm/s, 0.6 to 1.1 deg:\n", most[0], most[3]);
  std::printf("   the load within %.1f cm (%.1f %.1f %.1f) of the plan at the worst time, %.1f s; by the load alone %.1f, the aircraft %.1f, the estimate %.1f\n", 100 * radius, 100 * tube.x(), 100 * tube.y(), 100 * tube.z(), tube_at, 100 * share[0], 100 * share[1], 100 * share[2]);
  std::printf("   aircraft within %.0f deg of upright (%.1f s): none past 90 deg up to %.2f times these disturbances, and no cable slack up to %.2f times (%.1f s)\n", tilt, tilt_at, over_tilt, margin, margin_at);

  // 4. the model as it is
  Random random(1);
  int    outside = 0, turned = 0;
  double farthest = 0, share_most = 0;
  const int runs = static_cast<int>(knob("runs", 100));
  for (int run = 0; run < runs; ++run) {
    const size_t from = static_cast<size_t>(random.uniform(0, static_cast<double>(n) - 700));
    Error        e = Error::Zero();
    World        x = design.knot(from).x;
    bool         out = false, over = false;
    Eigen::Matrix<double, kW, 1> w = Eigen::Matrix<double, kW, 1>::Zero();
    double       until = 0;
    for (int k = 0; k < 600; ++k) {
      if (k * Design::kStep >= until) {  // each at one of its two ends, for some while
        for (int j = 0; j < kW; ++j) w[j] = random.uniform(0, 1) < 0.5 ? -most[j] : most[j];
        until += random.uniform(0.02, 0.8);
      }
      const Knot&    want = design.knot(from + k);
      const Gain     gain = design.gainAt(static_cast<double>(from + k) * Design::kStep);
      Unknown        d = base[from + k];
      d.force += w.head<3>();
      for (int i = 0; i < 4; ++i) d.shove[i] += w.segment<3>(3 + 3 * i);
      const Commands u = want.u - gain.x.cast<double>() * (errorOf(x, want.x) + w.tail<kX>());
      x = design.model().step(x, u, d, Design::kStep, 5);
      e = errorOf(x, design.knot(from + k + 1).x);
      const double off = e.head<3>().norm(), room = radii[(from + k + 1) / 10 * 10];
      farthest = std::max(farthest, off), share_most = std::max(share_most, off / room), out |= off > 1.02 * room;
      for (int i = 0; i < 4; ++i) over |= design.model().holds(i) && (x.uav[i].q * Vec3::UnitZ()).z() < 0;
    }
    outside += out, turned += over;
  }
  std::printf("the model itself, %d times 3 s with disturbances at their ends: %d left the tube, %d turned over; at most %.1f cm off, %.0f %% of the tube\n", runs, outside, turned, 100 * farthest, 100 * share_most);
}
