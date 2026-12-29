/// @file
/// How many flights ahead one core makes in a millisecond:   sampling_speed [HORIZON_STEPS]

#include "sampling.h"

#include <chrono>
#include <cstdio>

using namespace slung_load;
using namespace slung_load::lab;

int main(int argc, char** argv)
{
  const int           steps = argc > 1 ? std::atoi(argv[1]) : 100;
  const Vehicle       vehicle = Vehicle::load(VEHICLE_FILE);
  const Plan          plan = Plan::load(LOOP_PLAN);
  const ahead::Rig    rig(vehicle);
  const ahead::Air    air{vehicle.load_mass, 0.5 * vehicle.air_density * vehicle.load_area, 0.5 * vehicle.air_density * vehicle.uav_area};
  Track               track;
  SamplingSettings    settings;
  auto                then = std::chrono::steady_clock::now();
  const auto          since = [&] { return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - then).count(); };
  track.make(vehicle, plan, settings, air);
  std::printf("gains along the loop: %.2f s for %ld knots\n", since() * 1e-6, track.last() + 1);
  std::vector<Scout::Course> course(steps);
  for (int n = 0; n < steps; ++n) {
    course[n] = {&track.at(400 + n), std::min(n / 20, 8), {}};
    Spline::weights((n % 20) / 20.0, 0.2, course[n].weights);
  }
  ahead::World<double> s;
  const auto&          r = track.at(400);
  using V = ahead::V3<double>;
  s.p = V::of(r.p), s.v = V::of(r.v), s.w = V::of(r.w), s.q = {r.q.w(), r.q.x(), r.q.y(), r.q.z()};
  for (int i = 0; i < 4; ++i) {
    s.a[i] = {V::of(r.a[i].c), V::of(r.a[i].v), V::of(r.a[i].up), V::of(r.a[i].rate), 45, V::zero()};
  }
  Scout::Points points{};
  points[2][3][5] = 0.1f;
  const Scout::F look = 1.0f;
  std::array<Vec3, 4> out;
  out.fill(Vec3(1, 0, 0));
  std::vector<double> times;
  float               sum = 0;
  for (int n = 0; n < 3000; ++n) {
    then = std::chrono::steady_clock::now();
    const auto cost = Scout::fly(rig, settings.tuning, air, out, s, course, 0.01, points, look, 0.3);
    times.push_back(since());
    sum += cost[5];
  }
  std::ranges::sort(times);
  const double median = times[times.size() / 2];
  std::printf("%d flights of %d steps: median %.1f us, best %.1f, p99.9 %.1f: %.0f flights each ms, %.1f M steps/s (%g)\n", Scout::kLanes, steps, median,
              times[0], times[times.size() * 999 / 1000], Scout::kLanes * 1000 / median, Scout::kLanes * steps / median, sum);
}
