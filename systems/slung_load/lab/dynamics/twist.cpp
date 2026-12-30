/// PLAN=file.csv: another hover. HOOKS=x,y: other hooks.
/// The load is let go turned about the vertical by some degrees, below four aircraft that hover: how fast does the twist die?
///   lab/build.sh lab/dynamics/twist.cpp && build/lab/twist mpc|own SEED [DEGREES] [calm]     t, yaw of the load in degrees
#include "../baseline.h"
#include "../bench.h"

using namespace slung_load;
using namespace slung_load::lab;

int main(int argc, char** argv)
{
  const bool    own = std::string(argv[1]) == "own", calm = argc > 4;
  Vehicle       vehicle = Vehicle::load(VEHICLE_FILE);
  if (const char* hooks = std::getenv("HOOKS")) {  // "0.249,0.134": a rectangle in place of the square; not for the MPC
    double a = 0, b = 0;
    std::sscanf(hooks, "%lf,%lf", &a, &b);
    vehicle.load_hooks = {Vec3(a, b, 0.05), Vec3(a, -b, 0.05), Vec3(-a, -b, 0.05), Vec3(-a, b, 0.05)};
  }
  const char* file = std::getenv("PLAN");
  const Plan  plan = file ? Plan::load(file) : Plan::hover(vehicle, {0, 0, 5});
  Effects       effects = everyEffect(std::atoi(argv[2]));
  if (calm) {
    effects.noise = effects.wind = effects.mismatch = false;
  }
  const double angle = (argc > 3 ? std::atof(argv[3]) : 20) * std::numbers::pi / 180;
  Plant        plant(vehicle, MODEL_FILE, effects);
  State        x = plan.state(0);
  x.segment<4>(at::attitude) << std::cos(angle / 2), 0, 0, std::sin(angle / 2);
  for (int i = 0; i < 4; ++i) {  // the aircraft stay where they were
    const Vec3 moved = Eigen::AngleAxisd(angle, Vec3::UnitZ()) * vehicle.load_hooks[i] - vehicle.load_hooks[i];
    x.segment<3>(at::cable(i)) = (vehicle.cable_length * part(x, at::cable(i)) + moved).normalized();
  }
  plant.reset(x);
  test::Onboard onboard(plant, vehicle, effects);
  std::deque<Sight> wire;
  Sight             sight{};
  const auto        look = [&](double now) {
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
    if (own) {
      sight.formation_time = -1e9;  // the MPC gets nothing: each aircraft holds its own place
    }
    Sight given = sight;
    given.heard = sight.own;
    return given;
  };
  Baseline law;
  law.begin(vehicle, plan, 0.0);
  for (long k = 3000; k > 0; --k) {
    Sight given = look(-0.001 * k);
    if (k <= 300) {
      if (own && k == 300) {
        given.formation_time = given.time;  // it needs one path to begin with
      }
      law.step(given);
    }
  }
  for (long k = 0; k < 20000; ++k) {
    const Thrusts thrusts = law.step(look(0.001 * k));
    if (k % 20 == 0) {
      const Eigen::Quaterniond q = attitude(plant.formation());
      std::printf("%.3f,%.4f\n", 0.001 * k, std::atan2(2 * (q.w() * q.z() + q.x() * q.y()), 1 - 2 * (q.y() * q.y() + q.z() * q.z())) * 57.29578);
    }
    plant.step(thrusts);
  }
}
