/// Three ways to the same formation, without flying: Newton, a gradient flow by one computer, and one by the four aircraft, each of which moves only its own cable and
/// knows of the others only where they are (late and with an error) and has its own opinion of wind and mass. The load rests in between.
///   crystal_ways STARTS
#include "crystal.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <random>
#include <vector>

using namespace slung_load::lab::crystal;
using C = Crystal<4>;
using Pulls = C::Pulls;

namespace {

/// Where all come to rest: aircraft that are springs about the places they are sent to and push with the pull they were told, elastic cables, the load.
struct Rest
{
  Vec3               p{Vec3::Zero()};
  Eigen::Quaterniond q{Eigen::Quaterniond::Identity()};
  Pulls              craft;
};
Pulls restBelow(const Machine<4>& m, const Pulls& sent, const Pulls& told, const Vec3& force, Rest& x)
{
  Pulls f;
  for (int n = 0; n < 60; ++n) {
    Eigen::Matrix<double, 18, 1>  lacks = Eigen::Matrix<double, 18, 1>::Zero();
    Eigen::Matrix<double, 18, 18> K = 1e-4 * Eigen::Matrix<double, 18, 18>::Identity();
    for (int i = 0; i < 4; ++i) {
      const int    a = 6 + 3 * i;
      const Vec3   r = x.q * m.hooks[i], d = x.craft.col(i) - x.p - r;
      const double l = d.norm(), T = std::max(0.0, m.stiffness * (l - m.length)), g = T / l;
      const Vec3   u = d / l;
      f.col(i) = T * u;
      lacks.head<3>() += f.col(i), lacks.segment<3>(3) += r.cross(f.col(i));
      lacks.segment<3>(a) = m.soft * (sent.col(i) - x.craft.col(i)) + told.col(i) - f.col(i);
      Eigen::Matrix<double, 3, 6> B;
      B << Mat3::Identity(), -cross(r);
      const Mat3 Ki = g * Mat3::Identity() + ((T > 0 ? m.stiffness : 0) - g) * u * u.transpose();
      K.block<6, 6>(0, 0) += B.transpose() * Ki * B;
      K.block<3, 3>(3, 3) += f.col(i).dot(r) * Mat3::Identity() - 0.5 * (r * f.col(i).transpose() + f.col(i) * r.transpose());
      K.block<6, 3>(0, a) -= B.transpose() * Ki, K.block<3, 6>(a, 0) -= Ki * B;
      K.block<3, 3>(a, a) += Ki + m.soft * Mat3::Identity();
    }
    lacks.head<3>() -= force;
    if (lacks.norm() < 1e-8) break;
    Eigen::Matrix<double, 18, 1> step = K.partialPivLu().solve(lacks);
    step *= std::min(1.0, 0.3 / step.norm());
    x.p += step.head<3>();
    const Vec3 a = step.segment<3>(3);
    if (a.norm() > 1e-12) x.q = Eigen::Quaterniond(Eigen::AngleAxisd(a.norm(), a.normalized())) * x.q;
    x.craft.reshaped() += step.tail<12>();
  }
  return f;
}

Pulls placesOf(const Machine<4>& m, const Pulls& f)
{
  Pulls p;
  for (int i = 0; i < 4; ++i) {
    const double T = f.col(i).norm();
    p.col(i) = m.hooks[i] + (m.length + T / m.stiffness) * f.col(i) / T;
  }
  return p;
}

/// The pulls that belong to four places, if the load is where it should be: the directions as seen, the sizes from the balance.
Pulls seen(const Machine<4>& m, const Pulls& places, const Vec3& force)
{
  Eigen::Matrix<double, 6, 4> E;
  for (int i = 0; i < 4; ++i) {
    const Vec3 u = (places.col(i) - m.hooks[i]).normalized();
    E.col(i) << u, 3 * m.hooks[i].cross(u);
  }
  Vec6 b = Vec6::Zero();
  b.head<3>() = force;
  const Eigen::Vector4d T = E.colPivHouseholderQr().solve(b);
  Pulls f;
  for (int i = 0; i < 4; ++i) f.col(i) = std::max(T[i], 0.5) * E.block<3, 1>(0, i);
  return f;
}

}  // namespace

int main(int argc, char** argv)
{
  const int  starts = argc > 1 ? std::atoi(argv[1]) : 200;
  C          c(Machine<4>::ring());
  const auto m = c.machine();
  std::mt19937 rng(3);
  std::normal_distribution<double> gauss;
  const auto uniform = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
  constexpr double kDt = 0.02;
  const double     kPace = argc > 2 ? std::atof(argv[2]) : 1.0;  // 1/s
  struct Way { const char* name; double late, noise, belief; int same{0}, best{0}, fell{0}; std::vector<double> gaps{}; double gap{0}, worst{0}, rests{0}, load{0}, time{0}; int count{0}; };
  std::vector<Way> ways{{"newton", 0, 0, 0}, {"flow", 0, 0, 0}, {"own, all known", 0, 0, 0}, {"own, 40 ms late", 0.04, 0, 0}, {"own, + 1 cm", 0.04, 0.01, 0}, {"own, + opinions 20 %", 0.04, 0.01, 0.2}};
  for (int s = 0; s < starts; ++s) {
    const double mass = uniform(1.5, 6), wind = uniform(3, 12);
    Need need;
    const double drag = 0.06125 * wind * wind, from = uniform(0, 6.283);
    need.force = {uniform(0, 1) * drag * std::cos(from), uniform(0, 1) * drag * std::sin(from), mass * 9.81};
    need.unknown = anySide(wind, uniform(0, 4), mass * 9.81);
    Pulls start;
    do {
      start = c.cone(uniform(0.35, 1.2), need.force);
      for (double& v : start.reshaped()) v += 0.05 * need.force.z() / 4 * gauss(rng);
      start = c.balance(start, need.force);
    } while (!c.look(start, need).stands || c.look(start, need).margin < 0);
    Pulls best = start;
    c.settle(best, need, 300, 1.0);
    const double aim = c.look(best, need).value;
    for (Way& w : ways) {
      Pulls  f = start;
      double t = 0, value = 0, load = 0;
      bool   fell = false;
      if (&w == &ways[0]) {
        for (int k = 0; k < 500; ++k, t += kDt) {
          c.newton(f, need, 0.12);
          if (w.time >= 0 && c.look(f, need).value < aim + 0.5) break;
        }
        value = c.look(f, need).value;
      } else if (&w == &ways[1]) {
        double reached = -1;
        for (int k = 0; k < 3000; ++k, t += kDt) {
          Pulls g;
          c.look(f, need, &g);
          Pulls step = -2.0 * kDt * c.inner(g);
          step *= std::min(1.0, 0.12 / std::max(step.norm(), 1e-9));
          f += step;
          if (reached < 0 && c.look(f, need).value < aim + 0.5) reached = t;
        }
        value = c.look(f, need).value, t = reached < 0 ? 60 : reached;
      } else {
        // four computers
        std::array<Need, 4> opinion;
        for (auto& o : opinion) {
          o = need;
          o.force = need.force + w.belief * 0.25 * Vec3(gauss(rng) * drag, gauss(rng) * drag, 0.25 * gauss(rng) * need.force.z());
          o.unknown = need.unknown * std::pow(1 + w.belief * uniform(-1, 1), 2);
        }
        Pulls told = f, places = placesOf(m, f), slow = Pulls::Zero();  // each its own column
        std::deque<Pulls> wire;
        Rest rest;
        rest.craft = places;
        double reached = -1, late_value = 0; int late_count = 0;
        for (int k = 0; k < 3000 && !fell; ++k, t += kDt) {
          const Pulls real = restBelow(m, places, told, need.force, rest);
          const auto  there = c.look(c.balance(real, need.force), need);
          fell = !there.stands || real.colwise().norm().minCoeff() < 1e-6 || rest.p.norm() > 2;
          if (reached < 0 && there.value < aim + 0.5) reached = t;
          if (k > 2500) late_value += there.value, ++late_count, load += rest.p.norm();
          wire.push_back(rest.craft);
          while (std::ssize(wire) > 1 + std::lround(w.late / kDt)) wire.pop_front();
          slow *= std::exp(-kDt / 2.0);
          for (double& v : slow.reshaped()) v += w.noise * std::sqrt(1 - std::exp(-2 * kDt / 2.0)) * gauss(rng);
          for (int i = 0; i < 4; ++i) {
            Pulls heard = wire.front() + slow;      // where the others were, about
            heard.col(i) = rest.craft.col(i);
            Pulls mine = seen(m, heard, opinion[i].force);
            mine.col(i) = told.col(i);
            mine = c.balance(mine, opinion[i].force);
            Pulls g, other;
            if (!c.look(mine, opinion[i], &g).stands) continue;
            // its own three curvatures, by which it knows how far to go
            Mat3 h;
            for (int d = 0; d < 3; ++d) {
              Pulls beside = mine;
              beside(d, i) += 1e-4;
              c.look(beside, opinion[i], &other);
              h.col(d) = (other.col(i) - g.col(i)) / 1e-4;
            }
            const Eigen::SelfAdjointEigenSolver<Mat3> eigen(0.5 * (h + h.transpose()));
            Vec3 step = -eigen.eigenvectors() * (eigen.eigenvectors().transpose() * c.inner(g).col(i)).cwiseQuotient(eigen.eigenvalues().cwiseAbs().cwiseMax(0.3));
            step *= kPace * kDt;
            step *= std::min(1.0, 0.06 / std::max(step.norm(), 1e-9));
            // towards what the balance says that its pull should be, and its own step on J
            told.col(i) += kDt / 0.5 * (mine.col(i) - told.col(i)) + step;
          }
          places = placesOf(m, told);
        }
        value = late_value / std::max(late_count, 1), load /= std::max(late_count, 1), t = reached < 0 ? 60 : reached;
      }
      if (fell) { ++w.fell; continue; }
      const double gap = (value - aim) / aim;
      ++w.count, w.gaps.push_back(gap), w.gap += std::abs(gap), w.worst = std::max(w.worst, gap), w.same += std::abs(gap) < 1e-3, w.time += t, w.load += load;
    }
  }
  std::printf("%-24s %6s %6s %10s %10s %12s %8s\n", "way", "fell", "same", "gap half", "gap 90 %", "s to 0.5 W", "load cm");
  for (Way& w : ways) std::sort(w.gaps.begin(), w.gaps.end());
  for (const Way& w : ways) std::printf("%-24s %6d %5.0f%% %9.3f%% %9.3f%% %12.2f %8.2f\n", w.name, w.fell, 100.0 * w.same / w.count, 100 * w.gaps[w.gaps.size() / 2], 100 * w.gaps[w.gaps.size() * 9 / 10], w.time / w.count, 100 * w.load / w.count);
}
