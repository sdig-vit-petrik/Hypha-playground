/// The slopes that JointFilter has written out against those of small steps, at a moment of a loop.
#include <vector>
#include <Eigen/Core>
namespace { std::vector<Eigen::Matrix<double, 132, 1>> slopes; std::vector<double> offs; bool on = false; }
#define JOINT_RECORD(row, off_) if (on) { Eigen::Matrix<double, 132, 1> d = Eigen::Matrix<double, 132, 1>::Zero(); \
  for (int q = 0; q < (row).n; ++q) d[(row).at[q]] += (row).by[q]; slopes.push_back(d), offs.push_back(off_); }
#include "../test/flight.h"
#define private public
#include "joint_filter.h"
#undef private
#include "bench.h"
#include "hold.h"
#include "joint_onboard.h"
using namespace slung_load; using namespace slung_load::lab;
using E = JointFilter::Error;
static JointFilter moved(const JointFilter& f, int j, double by) { JointFilter g = f; g.by_.setZero(); g.by_[j] = by; const auto w = g.x_.uav; g.move(); return g; }
static E from(const JointFilter::Estimate& a, const JointFilter::Estimate& b)
{
  E e = E::Zero(); using Is = JointFilter::Is;
  for (int i = 0; i < 5; ++i) {
    const auto &p = i < 4 ? a.uav[i] : a.load, &q = i < 4 ? b.uav[i] : b.load; const int at = i < 4 ? 9 * i : 36;
    e.segment<9>(at) << p.position - q.position, p.velocity - q.velocity, rotationVector(p.attitude * q.attitude.conjugate());
    e.segment<6>(48 + 6 * i) << p.gyro_bias - q.gyro_bias, p.accelerometer_bias - q.accelerometer_bias;
  }
  e.segment<3>(Is::load_rate) = a.load.rate - b.load.rate;
  return e;
}
int main()
{
  const Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  std::optional<JointOnboard> rig; JointFilter::Estimate dummy;
  Scenario s = *std::ranges::find(scenarios(), std::string("real_loop"), &Scenario::name);
  test::Conditions c{.effects = everyEffect(3)}; s.happens(c);
  Hold law;
  fly(law, vehicle, planOf(vehicle, "loop"), s, 3, [&](double now, const Plant& plant, const Thrusts&, const Sight&) {
    if (!rig) { rig.emplace(plant, vehicle, c.effects, JointTuning{}); for (long k = 3000; k > 0; --k) rig->step(now - 0.001 * k); }
    const JointFilter before = *rig->single;
    const Tick* t = rig->step(now);
    if (!t || std::abs(now - 6.3) > 5e-4) return;
    const Tick tick = *t;
    JointFilter base = before; base.time_ = tick.time; base.hear(tick, 0.002);
    // one step on
    JointFilter::Slopes f; Eigen::MatrixXd F = Eigen::MatrixXd::Identity(132, 132), N(132, 132);
    JointFilter n = base; n.predict(0.002);
    JointFilter::turnColumns<132>(F.data(), n.slopes_);
    const double h = 1e-5;
    for (int j = 0; j < 132; ++j) {
      JointFilter a = moved(base, j, h), b = moved(base, j, -h); a.predict(0.002), b.predict(0.002);
      N.col(j) = (from(a.x_, n.x_) - from(b.x_, n.x_)) / (2 * h);
    }
    for (int r = 0; r < 48; ++r) for (int j = 0; j < 78; ++j) if (std::abs(F(j, r) - N(r, j)) > 2e-4 + 0.02 * std::abs(N(r, j))) std::printf("step %d by %d: %.5f, is %.5f\n", r, j, F(j, r), N(r, j));
    for (int r = 45; r < 48; ++r) for (int j = 116; j < 132; ++j) if (std::abs(F(j, r) - N(r, j)) > 1e-5) std::printf("step %d by %d: %.5f, is %.5f\n", r, j, F(j, r), N(r, j));
    // what is expected
    const auto look = [&](auto what, const char* name) {
      const auto all = [&](JointFilter g) { slopes.clear(), offs.clear(); on = true; what(g); on = false; return std::pair(slopes, offs); };
      n.cables_ = -1e9, n.tuning_.turns = false;
      const auto here = all(n);
      for (int j = 0; j < 132; ++j) {
        const auto a = all(moved(n, j, h)).second, b = all(moved(n, j, -h)).second;
        for (size_t m = 0; m < a.size(); ++m) {
          const double is = -(a[m] - b[m]) / (2 * h);
          if (std::abs(is - here.first[m][j]) > 0.01 + 0.02 * std::abs(is)) std::printf("%s %zu by %d: %.4f, is %.4f\n", name, m, j, here.first[m][j], is);
        }
      }
      std::printf("%s: %zu numbers looked at\n", name, here.first.size());
    };
    look([](JointFilter& g) { g.p_.setZero(); g.forces(0.002); }, "forces");
    look([&](JointFilter& g) { g.p_.setZero(); for (int q = 0; q < 4; ++q) g.fixes(q == 0 ? tick : Tick{}); }, "fixes");
    look([&](JointFilter& g) { g.p_.setZero(); g.cables(tick); }, "cables");
  });
}
