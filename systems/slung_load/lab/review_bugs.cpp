/// Small proofs, one for each finding of the review:   review_bugs mass|older|gap|cost|told
#include "baseline.h"
#include "bench.h"

using namespace slung_load;
using namespace slung_load::lab;

namespace {

const Vehicle vehicle = Vehicle::load(VEHICLE_FILE);

/// Does the estimate of the load's mass arrive when the load is not that of the file?
void mass()
{
  std::printf("true mass, its estimate at the start, after 5 s and 10 s of hover [kg]\n");
  for (int seed = 1; seed <= 14; ++seed) {
    Baseline law;
    const Scenario s{"", "hover", [](test::Conditions& c) { c.effects.mass_off = 0.6; }};
    double at[3] = {}, truth = 0;
    fly(law, vehicle, planOf(vehicle, "hover"), s, seed, [&](double now, const Plant& plant, const Thrusts&, const Sight& sight) {
      truth = plant.loadMass();
      at[0] = now == 0 ? sight.outside.load_mass : at[0];
      at[1] = std::abs(now - 5) < 1e-6 ? sight.outside.load_mass : at[1];
      at[2] = std::abs(now - 10) < 1e-6 ? sight.outside.load_mass : at[2];
    });
    std::printf("%5.2f  %5.2f %5.2f %5.2f   (%+.0f %% off the file, estimate %+.0f %% off the truth at 10 s)\n", truth, at[0], at[1], at[2],
                50 * (truth - 2), 100 * (at[2] / truth - 1));
  }
}

/// A trajectory that arrives after a newer one has begun: is it gone back to?
void older()
{
  const Plan    plan = Plan::load(LOOP_PLAN);
  UavController controller(vehicle, test::kGains), clean(vehicle, test::kGains);
  const auto    path = [&](double start, double lift) {
    HookTrajectory p = ownPath(vehicle, Plan::hover(vehicle, {0, 0, 5 + lift}), start, 0);
    p.knots.resize(41, p.knots.back());
    return p;
  };
  UavState state{path(0, 0).knots[0].position + Vec3(0, 0, 0.15), Vec3::Zero(), Eigen::Quaterniond::Identity(), Vec3::Zero()};
  for (auto* c : {&controller, &clean}) {
    c->follow(path(0.0, 0));
    c->follow(path(0.10, 1.0));  // the newest: up by 1 m
    c->step(0.12, state, 5.6);
  }
  controller.follow(path(0.05, 0));  // older than the one that is flown
  const auto sum = [](const Rotors& r) { return r[0] + r[1] + r[2] + r[3]; };
  std::printf("thrust along the newest path %.1f N; after an older one has arrived %.1f N\n", sum(*clean.step(0.122, state, 5.6)),
              sum(*controller.step(0.122, state, 5.6)));
}

/// The load's IMU is silent for 0.35 s, once: when is there a formation again?
void gap()
{
  for (const char* flight : {"loop", "hover"}) {
    for (int seed = 1; seed <= 3; ++seed) {
      Baseline       law;
      const Scenario s{"", flight, [](test::Conditions& c) { c.silent = [](double now, test::Part part, int) {
        return part == test::Part::load_imu && now >= 4.0 && now < 4.35; }; }};
      double last = 0, without = 0;
      const Result r = fly(law, vehicle, planOf(vehicle, flight), s, seed, [&](double now, const Plant&, const Thrusts&, const Sight& sight) {
        without += now - sight.formation_time > 0.05 ? 0.001 : 0;
        last = now;
      });
      std::printf("%s seed %d: without a formation for %.1f of %.1f s; load off %.1f cm RMS, %.0f cm at most\n", flight, seed, without, last,
                  100 * r.score.error_rms, 100 * r.score.error_max);
    }
  }
}

/// What the filters cost, one sample of the IMU each.
void cost()
{
  Plant plant(vehicle, MODEL_FILE, everyEffect(1));
  plant.reset(Plan::hover(vehicle, {0, 0, 5}).state(0));
  Sensors             sensors(plant, vehicle, everyEffect(1));
  UavFilter           uav(vehicle);
  LoadFilter          load(vehicle);
  std::vector<double> uavs, imus, ranges;
  const auto          took = [](auto&& what) {
    const auto begin = std::chrono::steady_clock::now();
    what();
    return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - begin).count();
  };
  for (long k = 0; k < 20000; k += 2) {
    const double now = 0.001 * static_cast<double>(k);
    const Imu    a = sensors.uavImu(0), b = sensors.loadImu();
    uavs.push_back(took([&] { uav.imu(now, a); }));
    if (k % 20 == 0) {
      uav.fix(now, sensors.fix(0));
    }
    for (int i = 0; i < 4; ++i) {
      load.uav(i, now, plant.uav(i));
      load.tension(i, now, sensors.tension(i));
    }
    imus.push_back(took([&] { load.imu(now, b); }));
    if (k % 20 == 0) {
      const double r = sensors.range(0);
      ranges.push_back(took([&] { load.range(0, now, r); }));
    }
  }
  for (auto [name, all] : {std::pair{"uav imu", &uavs}, {"load imu", &imus}, {"load range", &ranges}}) {
    std::ranges::sort(*all);
    std::printf("%-12s median %.1f us, p99 %.1f us\n", name, (*all)[all->size() / 2], (*all)[all->size() * 99 / 100]);
  }
}

/// The baseline that is told the truth of the load, and of the aircraft too: how much of its error is that of the estimates?
struct Told final : Law
{
  Baseline     law;
  const Plant* plant{nullptr};
  int          much{0};
  void begin(const Vehicle& v, const Plan& plan, double start) override { law.begin(v, plan, start); }
  Thrusts step(const Sight& sight) override
  {
    Sight better = sight;
    if (plant != nullptr && much > 0) {
      better.formation = plant->formation(), better.formation_time = sight.time;
      for (int i = 0; i < 4 && much > 1; ++i) {
        better.own[i].state = plant->uav(i);
      }
    }
    return law.step(better);
  }
};

void told()
{
  for (const char* flight : {"loop", "hover"}) {
    for (int much = 0; much < 3; ++much) {
      std::printf("%-6s%-38s", flight, much == 0 ? "as it is" : much == 1 ? "the load and the cables known" : "and the aircraft too");
      double all = 0;
      for (int seed = 1; seed <= 6; ++seed) {
        Told law;
        law.much = much;
        const Scenario s{"", flight};
        const double   e = 100 * fly(law, vehicle, planOf(vehicle, flight), s, seed,
                                     [&](double, const Plant& plant, const Thrusts&, const Sight&) { law.plant = &plant; }).score.error_rms;
        all += e / 6;
        std::printf(" %5.2f", e);
      }
      std::printf("   mean %.2f cm\n", all);
      std::fflush(stdout);
    }
  }
}

}  // namespace

int main(int argc, char** argv)
{
  const std::string what = argc > 1 ? argv[1] : "";
  if (what == "mass") mass();
  if (what == "older") older();
  if (what == "gap") gap();
  if (what == "cost") cost();
  if (what == "told") told();
}
