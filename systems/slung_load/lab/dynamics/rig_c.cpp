/// The Rig for Python (dyn.py): plain functions on flat arrays, so that a sweep costs microseconds per step.
///   clang++ -std=c++23 -O3 -march=native -ffp-contract=off -shared -I<eigen> rig_c.cpp -o librig.dylib

#include "rig.h"

using namespace slung_load::lab;

namespace {

constexpr int kShared = 19, kEach = 15, kWant = 21;

/// p: gravity, load mass, load inertia (3), arm, rotor_max, yaw_ratio, speed_max, lag, air, load area, aircraft area, wind (3), push (3);
/// then for each aircraft: mass, inertia (3), hook (3), hook on the load (3), length, stiffness, damping, strength, cut.
Rig rigOf(int n, const double* p)
{
  Rig r;
  r.gravity = p[0], r.load_mass = p[1], r.load_inertia = Rig::vec(p + 2), r.arm = p[5], r.rotor_max = p[6], r.yaw_ratio = p[7];
  r.speed_max = p[8], r.lag = p[9], r.air = p[10], r.load_area = p[11], r.craft_area = p[12], r.wind = Rig::vec(p + 13), r.push = Rig::vec(p + 16);
  for (int i = 0; i < n; ++i) {
    const double* c = p + kShared + kEach * i;
    r.craft.push_back({c[0], Rig::vec(c + 1), Rig::vec(c + 4), Rig::vec(c + 7), c[10], c[11], c[12], c[13], c[14] > 0.5});
  }
  return r;
}

Want wantAt(const double* w, int count, int n, double dtw, double t, int i)
{
  const double place = std::clamp(t / dtw, 0.0, static_cast<double>(count - 1));
  const int    k = std::min(static_cast<int>(place), std::max(count - 2, 0)), next = std::min(k + 1, count - 1);
  const double s = place - k, *a = w + kWant * (n * k + i), *b = w + kWant * (n * next + i);
  const auto   get = [&](int j) { return Vec3((1 - s) * Rig::vec(a + j) + s * Rig::vec(b + j)); };
  return {get(0), get(3), get(6), get(9), get(12).normalized(), get(15), get(18)};
}

struct Loop  ///< the aircraft on their paths; everything that a flight needs between two steps
{
  Rig     rig;
  Tracker law;
  const double* wants;
  int     count, late;
  double  dtw;
  double  moments[7];  ///< push on the load from, until, x, y, z; the aircraft whose cable is cut at `cut_at`

  /// The commands go through a queue: they are `late` steps old when they reach the rotors.
  void fly(double* x, double t0, int steps, double dt, double* out, int every, double* commands_out = nullptr)
  {
    const int                        n = rig.count();
    std::vector<std::vector<double>> queue(late + 1, std::vector<double>(4 * n));
    const Vec3                       push = rig.push;
    for (int k = 0; k < steps; ++k) {
      const double t = t0 + k * dt;
      rig.push = push;
      if (t >= moments[0] - 1e-9 && t < moments[1] - 1e-9) {
        rig.push += Rig::vec(moments + 2);
      }
      if (moments[5] >= 0 && t >= moments[6] - 1e-9) {
        rig.craft[static_cast<int>(moments[5])].cut = true;
      }
      if (out && k % every == 0) {
        std::copy_n(x, rig.states(), out + (k / every) * rig.states());
      }
      auto& now = queue[k % (late + 1)];
      for (int i = 0; i < n; ++i) {
        law.step(rig, i, x, wantAt(wants, count, n, dtw, t, i), rig.line(x, i), now.data() + 4 * i);
      }
      if (k == 0) {
        std::fill(queue.begin(), queue.end(), now);
      }
      const auto& given = queue[(k + 1) % (late + 1)];
      if (commands_out && k % every == 0) {
        std::copy(given.begin(), given.end(), commands_out + (k / every) * 4 * n);
      }
      rig.step(x, given.data(), dt);
    }
  }
};

Loop loopOf(int n, const double* p, const double* law, const double* wants, int count, double dtw, const double* moments)
{
  Loop l{rigOf(n, p), {}, wants, count, static_cast<int>(law[7]), dtw, {}};
  l.law = {law[0], law[1], law[2], law[3], law[4], law[5], law[6] > 0.5, law[8] > 0.5};
  std::copy_n(moments, 7, l.moments);
  return l;
}

/// Central differences of a flow in the error coordinates.
template <class Flow>
void jacobian(const Rig& rig, const double* x, double eps, double* a, const Flow& flow)
{
  const int           m = rig.errors(), s = rig.states();
  std::vector<double> e(m), p(s), q(s), at(s), d(m), f(m);
  std::copy_n(x, s, at.data());
  flow(at.data());
  for (int j = 0; j < m; ++j) {
    const double h = j >= 12 * (rig.count() + 1) ? eps * 100 : eps;  // rotor speeds are in rad/s
    std::fill(e.begin(), e.end(), 0.0);
    e[j] = h;
    rig.plus(x, e.data(), p.data());
    e[j] = -h;
    rig.plus(x, e.data(), q.data());
    flow(p.data()), flow(q.data());
    rig.minus(p.data(), at.data(), d.data());
    rig.minus(q.data(), at.data(), f.data());
    for (int i = 0; i < m; ++i) {
      a[i * m + j] = (d[i] - f[i]) / (2 * h);  // row major
    }
  }
}

}  // namespace

extern "C" {

void rig_accelerations(int n, const double* p, const double* x, double* a) { rigOf(n, p).accelerations(x, a); }

void rig_lines(int n, const double* p, const double* xs, int rows, double* tension, double* length)
{
  const Rig r = rigOf(n, p);
  for (int k = 0; k < rows; ++k) {
    for (int i = 0; i < n; ++i) {
      const auto line = r.line(xs + k * r.states(), i);
      tension[k * n + i] = line.tension, length[k * n + i] = line.length;
    }
  }
}

/// commands: `rows` rows, each held for `hold` steps; the last one stays.
void rig_fly(int n, const double* p, double* x, const double* commands, int rows, int hold, int steps, double dt, double* out, int every)
{
  const Rig r = rigOf(n, p);
  for (int k = 0; k < steps; ++k) {
    if (out && k % every == 0) {
      std::copy_n(x, r.states(), out + (k / every) * r.states());
    }
    r.step(x, commands + 4 * n * std::min(k / hold, rows - 1), dt);
  }
}

void rig_jacobian(int n, const double* p, const double* x, const double* commands, int steps, double dt, double eps, double* a, double* b)
{
  const Rig r = rigOf(n, p);
  jacobian(r, x, eps, a, [&](double* s) {
    for (int k = 0; k < steps; ++k) r.step(s, commands, dt);
  });
  const int           m = r.errors(), s = r.states(), u = r.inputs();
  std::vector<double> c(commands, commands + u), y(x, x + s), z(s), d(m);
  std::vector<double> at(x, x + s);
  for (int k = 0; k < steps; ++k) r.step(at.data(), commands, dt);
  for (int j = 0; j < u; ++j) {
    std::vector<double> sum(m, 0.0);
    for (double sign : {1.0, -1.0}) {
      std::copy_n(x, s, z.data());
      c[j] = commands[j] + sign * 1e-4;
      for (int k = 0; k < steps; ++k) r.step(z.data(), c.data(), dt);
      r.minus(z.data(), at.data(), d.data());
      for (int i = 0; i < m; ++i) sum[i] += sign * d[i] / 2e-4;
    }
    c[j] = commands[j];
    for (int i = 0; i < m; ++i) b[i * u + j] = sum[i];
  }
}

void rig_plus(int n, const double* p, const double* x, const double* e, double* out) { rigOf(n, p).plus(x, e, out); }
void rig_minus(int n, const double* p, const double* y, const double* x, double* e) { rigOf(n, p).minus(y, x, e); }

/// law: position, velocity, tilt, tilt_rate, heading_rate, share, moment, late (steps), limits.
void loop_fly(int n, const double* p, const double* law, const double* wants, int count, double dtw, const double* moments, double* x, double t0,
              int steps, double dt, double* out, int every, double* commands)
{
  loopOf(n, p, law, wants, count, dtw, moments).fly(x, t0, steps, dt, out, every, commands);
}

void loop_jacobian(int n, const double* p, const double* law, const double* wants, int count, double dtw, const double* x, double t0, int steps,
                   double dt, double eps, double* a)
{
  const double nothing[7]{-1, -1, 0, 0, 0, -1, 0};
  Loop         l = loopOf(n, p, law, wants, count, dtw, nothing);
  jacobian(l.rig, x, eps, a, [&](double* s) { l.fly(s, t0, steps, dt, nullptr, 1); });
}

/// u = u_ref + K (x less x_ref), each clipped to what a rotor can do: refs and gains every `hold` steps; the last one stays.
/// gains: rows x (4n) x errors. Returns the number of steps flown until a body was `far` from its reference.
int feedback_fly(int n, const double* p, double* x, const double* x_ref, const double* u_ref, const double* gains, int rows, int hold, int steps,
                 double dt, double far, double* out, int every, const double* moments)
{
  Rig                 r = rigOf(n, p);
  const int           m = r.errors(), s = r.states(), u = r.inputs();
  std::vector<double> e(m), c(u);
  const Vec3          push = r.push;
  using Row = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
  for (int k = 0; k < steps; ++k) {
    const double t = k * dt;
    r.push = push;
    if (t >= moments[0] - 1e-9 && t < moments[1] - 1e-9) r.push += Rig::vec(moments + 2);
    if (moments[5] >= 0 && t >= moments[6] - 1e-9) r.craft[static_cast<int>(moments[5])].cut = true;
    if (out && k % every == 0) std::copy_n(x, s, out + (k / every) * s);
    const int j = std::min(k / hold, rows - 1);
    r.minus(x, x_ref + j * s, e.data());
    if (Rig::vec(e.data()).norm() > far) return k;
    Eigen::Map<Eigen::VectorXd>(c.data(), u) =
      Eigen::Map<const Eigen::VectorXd>(u_ref + j * u, u) + Eigen::Map<const Row>(gains + static_cast<long>(j) * u * m, u, m) * Eigen::Map<Eigen::VectorXd>(e.data(), m);
    for (double& v : c) v = std::clamp(v, 0.0, r.rotor_max);
    r.step(x, c.data(), dt);
  }
  return steps;
}
}
