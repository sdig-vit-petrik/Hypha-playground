/// @file
/// A parabola: the formation throws itself and the load up, and for a while the load flies free, in no gravity, between slack cables; then it is
/// caught. With taut cables a load always feels them:   sampling_throw LAW FIRST LAST [SECONDS_FREE] [PART_OF_G]
/// Prints how much the load felt in the free part, and how the catch went. PART_OF_G is what is left of gravity in the plan (0.02).

#include "baseline.h"
#include "bench.h"
#include "sampling.h"

#include <fstream>
#include <unistd.h>

using namespace slung_load;
using namespace slung_load::lab;

namespace {

struct Parabola
{
  double free{0.8}, left{0.02}, ramp{0.2}, push{0.9};  ///< s, part of g, s, s

  double fall() const { return -(1 - left) * 9.81; }
  /// Up for `push` with an acceleration that brings the speed for a symmetrical arc, the arc, and the same again.
  double up() const { return -fall() * (free + ramp) / 2 / (push - ramp); }
  double starts() const { return 0.5 + push; }
  double total() const { return 1.0 + 2 * push + free + ramp; }
  double acceleration(double t) const
  {
    const auto step = [&](double at) { return 0.5 - 0.5 * std::cos(std::numbers::pi * std::clamp((t - at) / ramp, 0.0, 1.0)); };
    const double a = 0.5, b = a + push - ramp, c = b + ramp + free, d = c + push;
    return up() * step(a) + (fall() - up()) * step(b) + (up() - fall()) * step(c) - up() * step(d - ramp + ramp * 0.0);
  }
};

Plan planOf(const Vehicle& vehicle, const Parabola& arc)
{
  const State  rest = Plan::hover(vehicle, {0, 0, 5}).state(0);
  std::string  name = "/tmp/slung_parabola_" + std::to_string(getpid()) + ".csv";
  std::ofstream file(name);
  file << "t,px,py,pz,qw,";
  for (int n = 5; n <= kStates + kInputs; ++n) {
    file << "x" << n << (n < kStates + kInputs ? "," : "\n");
  }
  file.precision(12);
  double       z = 5, v = 0;
  constexpr int kFine = 50;
  const long   knots = std::lround(std::ceil((arc.total() + 0.5) / 0.05));
  const double tension = rest[at::tension(0)];
  const auto   pull = [&](double t) { return tension * std::max(0.0, 1 + arc.acceleration(t) / vehicle.gravity); };
  for (long k = 0; k <= knots; ++k) {
    const double t = static_cast<double>(k) * 0.05;
    State        x = rest;
    x[2] = z, x[at::velocity + 2] = v;
    file << t;
    for (int i = 0; i < 4; ++i) {
      x[at::tension(i)] = pull(t);
    }
    for (int n = 0; n < kStates; ++n) {
      file << ',' << x[n];
    }
    for (int i = 0; i < 4; ++i) {
      file << ",0,0,0," << (pull(t + 0.05) - pull(t)) / 0.05;
    }
    file << '\n';
    for (int n = 0; n < kFine; ++n) {
      const double h = 0.05 / kFine, a = arc.acceleration(t + (n + 0.5) * h);
      z += h * v + h * h / 2 * a, v += h * a;
    }
  }
  file.close();
  const Plan plan = Plan::load(name);
  unlink(name.c_str());
  return plan;
}

}  // namespace

int main(int argc, char** argv)
{
  const Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  Parabola      arc;
  if (argc > 4) {
    arc.free = std::atof(argv[4]);
  }
  if (argc > 5) {
    arc.left = std::atof(argv[5]);
  }
  const Plan plan = planOf(vehicle, arc);
  const bool trace = std::getenv("S_TRACE") != nullptr;
  Scenario   scenario{"parabola", "hover"};
  std::printf("law,seed,lost,free_s,felt_mean_g,felt_most_g,all_slack_ms,tension_most,tilt_deg,apart_m,rms_cm,max_cm,end_cm,height_m\n");
  for (int seed = std::atoi(argv[2]); seed <= std::atoi(argv[3]); ++seed) {
    const std::unique_ptr<Law> law = std::string(argv[1]) == "baseline" ? std::unique_ptr<Law>(new Baseline) : std::unique_ptr<Law>(new Sampling);
    double                     sum = 0, most = 0, slack = 0, high = 0;
    long                       count = 0;
    const Result r = fly(*law, vehicle, plan, scenario, static_cast<unsigned>(seed), [&](double now, const Plant& plant, const Thrusts& thrusts, const Sight&) {
      const double felt = plant.specificForce(0).norm() / vehicle.gravity;
      const bool   loose = plant.tension(0) + plant.tension(1) + plant.tension(2) + plant.tension(3) <= 0;
      high = std::max(high, plant.formation()[2] - 5);
      if (now >= arc.starts() && now < arc.starts() + arc.free) {
        sum += felt, ++count, most = std::max(most, felt);
        slack += loose;
      }
      if (trace && std::lround(now * 1000) % 50 == 0 && now < arc.total() + 1) {
        double f = 0;
        for (double x : thrusts[0]) {
          f += x;
        }
        std::fprintf(stderr, "%.2f z %.2f wanted %.2f felt %.2f g T %.0f %.0f %.0f %.0f above %.2f thrust %.0f\n", now, plant.formation()[2], plan.state(now)[2],
                     felt, plant.tension(0), plant.tension(1), plant.tension(2), plant.tension(3), plant.uav(0).position.z() - plant.formation()[2], f);
      }
    });
    std::printf("%s,%d,%d,%.2f,%.3f,%.3f,%.0f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f\n", argv[1], seed, r.lost, arc.free, sum / count, most, slack, r.score.tension_max,
                r.score.tilt_max_deg, r.score.separation_min, 100 * r.score.error_rms, 100 * r.score.error_max, 100 * r.score.error_end, high);
  }
}
