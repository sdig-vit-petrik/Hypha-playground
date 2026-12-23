// Flights with some of the effects, one line for each seed:   fly_seeds lag,noise,mismatch,wind,sensed 1 10
// `sensed`: it flies on the filters; `told`: the MPC knows the load's mass and the wind; `airless`: no drag
// NAME=VALUE among the effects sets one: wind=6 (m/s), gusts=2 (m/s RMS), lost=0.5 (of the trajectories),
// late=0.02 (s, of what the aircraft say to the load), mass=0.4 (the most that the load's mass is off), lift=35 (N up on the
// load), knock=40 (N on the first aircraft, towards the load), cell=0.5/-1 (its load cell: factor/offset in N), and in times of
// what plant.h has: mismatch=3
// An aircraft of 40 g, five times smaller, in the units of this one: lengths times 5, times and speeds times the root of 5, masses times
// 102. small=1 (its inertia and yaw, and the air), tau=0.07 (s, the lag of the rotors), lead=0.03 (s, what is left of it once it is made up
// for), known=0.7 (times the true lag), rotor=24 (N, the most of one), nocell=0.02 (the pull from accelerometer and rotor speeds, their
// strength known to 2 %), wake=1 and inflow=1 (downwash, and the thrust lost to air along the axis), drift=0.06 (m RMS that the fixes
// are off, for dtime=2 s, shared=0.5 of it by all four), arrival=0.05 (s, of the trajectories), the noises pos, vel, range, gyro, acc, and
// the gains kp, kv, kt, kr
// And with something going wrong (flight.h has the names):    fly_seeds lag,noise,mismatch,wind,sensed 1 10 loop cell
#include "flight.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <string>

int main(int argc, char** argv)
{
  using namespace slung_load;
  if (argc < 4) {
    std::fprintf(stderr, "fly_seeds EFFECTS FIRST LAST [loop|back|hover [FAULT]]\n");
    return 2;
  }
  const std::string effects = argv[1], flight = argc > 4 ? argv[4] : "loop";
  const auto        on = [&](const char* name) { return effects.find(name) != std::string::npos; };
  Vehicle           vehicle = Vehicle::load(VEHICLE_FILE);
  const Plan        plan = flight == "hover" ? Plan::hover(vehicle, {0, 0, 5})
                                             : Plan::load(flight == "back" ? BACK_PLAN : LOOP_PLAN);
  for (int seed = std::atoi(argv[2]); seed <= std::atoi(argv[3]); ++seed) {
    vehicle = Vehicle::load(VEHICLE_FILE);
    test::Conditions conditions{.after = flight == "hover" ? 10.0 : 3.0,
                                .effects = {.rotor_lag = on("lag"), .drag = !on("airless"), .noise = on("noise"),
                                            .mismatch = on("mismatch"), .wind = on("wind"), .seed = static_cast<unsigned>(seed)},
                                .told = on("told"),
                                .sensed = on("sensed"),
                                .hold = 3.0};
    std::istringstream words(effects);
    for (std::string word; std::getline(words, word, ',');) {
      const size_t at = word.find('=');
      if (at == std::string::npos) {
        continue;
      }
      const std::string name = word.substr(0, at);
      const double      value = std::atof(word.c_str() + at + 1);
      Effects&          e = conditions.effects;
      if (name == "wind") {
        e.wind_mean = value;
      } else if (name == "gusts") {
        e.wind_turbulence = value;
      } else if (name == "lost") {
        conditions.lost = value;
      } else if (name == "late") {
        conditions.late = value;
      } else if (name == "lift") {
        e.push = Spell{2.0, 2.4, Vec3(0, 0, value)};
      } else if (name == "knock") {
        e.knock = Spell{2.0, 2.3, value * Vec3(-0.6, -0.6, -0.53)};
      } else if (name == "cell") {
        const char* offset = std::strchr(word.c_str(), '/');
        e.cell = Lie{flight == "loop" ? 5.0 : 2.0, 1e9, value, offset != nullptr ? std::atof(offset + 1) : 0.0};
      } else if (name == "wake") {
        e.wake = value;
      } else if (name == "inflow") {
        e.inflow = value;
      } else if (name == "drift") {
        e.drift = value;
      } else if (name == "nocell") {
        e.no_cell = true;
        e.calibrated = value;
      } else if (name == "arrival") {
        conditions.arrival = value;
      } else if (name == "lead") {
        conditions.lead = value;
      } else if (name == "known") {
        conditions.lag_known = value;
      } else if (name == "dtime") {
        e.drift_time = value;
      } else if (name == "shared") {
        e.shared = value;
      } else if (name == "kp") {
        conditions.gains.position = value;
      } else if (name == "kv") {
        conditions.gains.velocity = value;
      } else if (name == "kt") {
        conditions.gains.tilt = value;
      } else if (name == "kr") {
        conditions.gains.tilt_rate = value;
      } else if (name == "tau") {
        vehicle.rotor_lag = value;
      } else if (name == "rotor") {
        vehicle.rotor_turns *= std::sqrt(value / vehicle.rotor_max);
        vehicle.rotor_max = value;
      } else if (name == "small") {  // the inertia and the air of a Crazyflie, scaled up
        vehicle.uav_inertia = Vec3(0.061, 0.061, 0.082);
        vehicle.air_density = 1.0;
        vehicle.yaw_ratio = 0.0104;
      } else if (name == "gyro") {
        vehicle.noise.gyro = value;
      } else if (name == "acc") {
        vehicle.noise.accelerometer = value;
      } else if (name == "pos") {
        vehicle.noise.position = value;
      } else if (name == "vel") {
        vehicle.noise.velocity = value;
      } else if (name == "range") {
        vehicle.noise.range = value;
      } else if (name == "mass") {
        e.mass_off = value;
      } else if (name == "mismatch") {
        e.stiffness_most = 1 + value * (e.stiffness_most - 1);
        e.length_off *= value;
        e.mass_off *= value;
        e.thrust_off *= value;
      } else {
        std::fprintf(stderr, "'%s' is nothing to set\n", name.c_str());
        return 2;
      }
    }
    if (argc > 5) {
      const auto& all = test::faults();
      const auto  fault = std::ranges::find_if(all, [&](const test::Fault& f) { return f.name == std::string(argv[5]); });
      if (fault == all.end()) {
        std::fprintf(stderr, "no fault has the name '%s'\n", argv[5]);
        return 2;
      }
      fault->happens(conditions);
    }
    std::printf("%2d ", seed);
    test::fly(vehicle, plan, conditions);
  }
}
