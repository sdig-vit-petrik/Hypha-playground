/// @file
/// What pushes a hovering formation comes back from:   sampling_map LAW FIRST_SEED LAST_SEED [UP|SIDE|DOWN|TIP] FORCES SECONDS
/// LAW is baseline or sampling (then as the S_ variables say); FORCES and SECONDS are lists with commas. Unlike the bench it lets
/// the load go further than 8 m, and waits for 12 s after the push. One CSV line for each flight.

#include "baseline.h"
#include "bench.h"
#include "sampling.h"

#include <cstring>
#include <sstream>

using namespace slung_load;
using namespace slung_load::lab;

namespace {

std::vector<double> numbers(const char* text)
{
  std::vector<double> result;
  std::istringstream  all(text);
  for (std::string one; std::getline(all, one, ',');) {
    result.push_back(std::stod(one));
  }
  return result;
}

}  // namespace

int main(int argc, char** argv)
{
  if (argc < 7) {
    return 2;
  }
  const Vehicle     vehicle = Vehicle::load(VEHICLE_FILE);
  const Plan        plan = Plan::hover(vehicle, {0, 0, 5});
  const std::string way = argv[4], name = argv[1];
  const Vec3        along = way == "UP" ? Vec3(0, 0, 1) : way == "DOWN" ? Vec3(0, 0, -1) : way == "SIDE" ? Vec3(0.6, 0.8, 0) : Vec3(0.42, 0.56, 0.714);
  const char*       label = std::getenv("S_NAME");
  for (const double force : numbers(argv[5])) {
    for (const double lasts : numbers(argv[6])) {
      for (int seed = std::atoi(argv[2]); seed <= std::atoi(argv[3]); ++seed) {
        Effects effects = everyEffect(static_cast<unsigned>(seed));
        effects.push = Spell{2.0, 2.0 + lasts, force * along};
        Plant plant(vehicle, MODEL_FILE, effects);
        plant.reset(plan.state(0));
        test::Onboard        onboard(plant, vehicle, effects);
        std::unique_ptr<Law> law = name == "baseline" ? std::unique_ptr<Law>(new Baseline) : std::unique_ptr<Law>(new Sampling);
        Sight                sight{};
        std::deque<Sight>    wire;
        law->begin(vehicle, plan, 0.0);
        double  far = 0, up = 0, tilt = 0, snap = 0, apart = 1e9, back = -1, slack = 0, end = 0, low = 0, near = 1e9;
        bool    lost = false;
        for (long k = -3000; k < std::lround((14.0 + lasts) * 1000); ++k) {
          const double now = static_cast<double>(k) * 0.001;
          onboard.step(now);
          sight.time = now;
          for (int i = 0; i < 4; ++i) {
            if (const auto state = onboard.uavs[i].state()) {
              sight.own[i] = {*state, onboard.tensions[i], onboard.felt[i]};
            }
          }
          if (const auto formation = onboard.load.formation()) {
            sight.formation = *formation, sight.formation_time = onboard.load.time(), sight.outside = onboard.load.outside();
          }
          wire.push_back(sight);
          while (wire.size() > 1 && wire[1].time <= now - 0.005 + 1e-9) {
            wire.pop_front();
          }
          Sight given = sight;
          given.heard = wire.front().own;
          given.formation = wire.front().formation, given.formation_time = wire.front().formation_time, given.outside = wire.front().outside;
          if (k < -300) {
            continue;
          }
          Thrusts thrusts = law->step(given);
          if (k < 0) {
            continue;
          }
          for (Rotors& r : thrusts) {
            for (double& f : r) {
              f = std::isfinite(f) ? std::clamp(f, 0.0, vehicle.rotor_max) : 0.0;
            }
          }
          const State x = plant.formation();
          const Vec3  e = part(x, at::position) - Vec3(0, 0, 5);
          end = e.norm(), far = std::max(far, end), up = std::max(up, e.z()), low = std::min(low, e.z());
          if (end > 0.3) {
            back = now;
          }
          bool loose = true;
          for (int i = 0; i < 4; ++i) {
            const UavState a = plant.uav(i);
            tilt = std::max(tilt, std::acos(std::clamp(a.attitude.toRotationMatrix()(2, 2), -1.0, 1.0)) * 57.2958);
            snap = std::max(snap, plant.tension(i)), loose = loose && plant.tension(i) <= 0;
            near = std::min(near, (a.position - part(x, at::position)).norm());
            for (int j = 0; j < i; ++j) {
              apart = std::min(apart, (a.position - plant.uav(j).position).norm());
            }
          }
          slack += loose ? 0.001 : 0;
          if (!x.allFinite() || end > 60) {
            lost = true;
            break;
          }
          plant.step(thrusts);
        }
        lost = lost || end > 0.5 || apart < 0.55 || near < 0.4;
        std::printf("%s,%s,%.0f,%.2f,%d,%d,%.2f,%.2f,%.2f,%.0f,%.0f,%.2f,%.2f,%.2f,%.2f\n", label ? label : name.c_str(), way.c_str(), force, lasts, seed,
                    lost, up, low, far, tilt, snap, apart, near, slack, back < 0 ? 0 : back - 2.0);
        std::fflush(stdout);
      }
    }
  }
}
