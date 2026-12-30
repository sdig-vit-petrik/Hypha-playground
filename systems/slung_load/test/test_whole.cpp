// The controller of the whole machine without a bus: its filter, its designs, and flights in which it hears nothing but the sensors.
#include "slung_load/holding.h"
#include "slung_load/hover_gain.h"
#include "slung_load/plant.h"
#include "slung_load/sensors.h"
#include "slung_load/tick_gatherer.h"
#include "slung_load/whole_law.h"

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <functional>
#include <limits>

#include <unistd.h>

namespace {

using namespace slung_load;

const Effects kEverything{.rotor_lag = true, .drag = true, .noise = true, .mismatch = true, .wind = true, .seed = 3};

/// What the sensors say at one time; every tenth has also the slow ones.
Tick measure(Sensors& sensors, double now, bool slow)
{
  Tick tick;
  tick.time = now;
  for (int i = 0; i < kUavs; ++i) {
    auto& from = tick.aircraft[i];
    from.imu = sensors.uavImu(i), from.rotor_speeds = sensors.rotorSpeeds(i), from.cell = sensors.tension(i);
    if (slow) {
      from.fix = sensors.fix(i), from.range = sensors.range(i);
    }
  }
  tick.load = sensors.loadImu();
  return tick;
}

/// The world, held still for 3 s, and then flown.
struct Machine
{
  static constexpr double kHeld = 3.0;  // s

  Vehicle         vehicle;
  Plant           plant;
  Sensors         sensors;
  JointPair       filter;
  whole::WholeLaw law{vehicle};
  long            steps{0};

  Machine(const Effects& effects, const State& start, const Vehicle& what = Vehicle::load(VEHICLE_FILE), std::unique_ptr<Air> air = nullptr, const JointTuning& tuning = {})
    : vehicle(what), plant(vehicle, MODEL_FILE, effects, std::move(air)), sensors(plant, vehicle, effects), filter(vehicle, tuning)
  {
    plant.reset(start);
    for (; steps < std::lround(kHeld / Plant::kStep); ++steps) {
      this->hear();
    }
  }
  double now() const
  {
    return static_cast<double>(steps) * Plant::kStep;
  }
  void hear()
  {
    if (steps % 2 == 0) {
      filter.step(measure(sensors, this->now(), steps % 20 == 0));
    }
  }
  double error(const Vec3& wanted) const
  {
    return (part(plant.formation(), at::position) - wanted).norm();
  }
  /// @p look is called after each step.
  void fly(double seconds, const std::function<void()>& look = [] {})
  {
    for (const long end = steps + std::lround(seconds / Plant::kStep); steps < end;) {
      this->hear();
      whole::Seen seen{.time = this->now(), .known = filter.time(), .formation = filter.formation().value(), .outside = filter.outside(), .learnt = filter.learnt()};
      for (int i = 0; i < kUavs; ++i) {
        seen.heard[i] = {seen.learnt.uavs[i].attitude, seen.learnt.uavs[i].rate, sensors.rotorSpeeds(i)};
      }
      whole::Thrusts thrusts = law.step(seen, true);
      for (Rotors& each : thrusts) {
        for (double& thrust : each) {
          ASSERT_TRUE(std::isfinite(thrust)) << this->now();
          thrust = std::clamp(thrust, 0.0, vehicle.rotor_max);
        }
      }
      plant.step(thrusts);
      ++steps;
      look();
    }
  }
};

const Vec3 kThere{0, 0, 5};

Plan hover()
{
  return Plan::hover(Vehicle::load(VEHICLE_FILE), kThere);
}

// ------------------------------------------------------------------------------------------- the samples

TEST(TickGatherer, ATickIsGivenOutOnceAllThatIsFastIsThere)
{
  const Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  Plant         plant(vehicle, MODEL_FILE, kEverything);
  plant.reset(hover().state(0));
  Sensors      sensors(plant, vehicle, kEverything);
  const Tick   whole = measure(sensors, 1.0, true);
  TickGatherer ticks;
  EXPECT_FALSE(ticks.next(1.0));
  ticks.at(1.0)->load = whole.load;
  ticks.at(1.0)->aircraft = whole.aircraft;
  ticks.at(1.0)->aircraft[2].cell.reset();
  ticks.at(1.002)->load = whole.load;
  EXPECT_FALSE(ticks.next(1.002)) << "a load cell is missing";
  ticks.at(1.0)->aircraft[2].cell = 7.0;
  const auto tick = ticks.next(1.002);
  ASSERT_TRUE(tick);
  EXPECT_EQ(tick->time, 1.0);
  EXPECT_EQ(tick->aircraft[2].cell, 7.0);
  EXPECT_TRUE(tick->aircraft[3].fix);
  EXPECT_FALSE(ticks.next(1.002));
}

TEST(TickGatherer, WhatIsMissingIsNotWaitedForLongAndWhatIsLateIsNotTaken)
{
  TickGatherer ticks;
  ticks.at(1.002)->load = Imu{};
  ticks.at(1.0)->aircraft[0].cell = 5.0;  // they may come in any order
  EXPECT_FALSE(ticks.next(1.003));
  const auto first = ticks.next(1.004);
  ASSERT_TRUE(first);
  EXPECT_EQ(first->time, 1.0);
  EXPECT_FALSE(first->load);
  EXPECT_FALSE(ticks.next(1.004));
  EXPECT_EQ(ticks.at(1.0), nullptr);
  EXPECT_EQ(ticks.at(std::numeric_limits<double>::quiet_NaN()), nullptr);
  EXPECT_NE(ticks.at(-5.0), nullptr) << "the clock has started again";
}

// ------------------------------------------------------------------------------------------- the filter

TEST(JointFilter, ItFindsTheLoadAndWhatNoFileKnows)
{
  Machine machine(kEverything, hover().state(0));
  machine.law.fly(whole::makeDesigns(machine.vehicle, hover(), "", false), 0);
  machine.fly(5.0);
  const State truth = machine.plant.formation(), found = machine.filter.formation().value();
  EXPECT_LT((part(found, at::position) - part(truth, at::position)).norm(), 0.02);
  EXPECT_LT(attitude(found).angularDistance(attitude(truth)), 0.04);
  EXPECT_NEAR(machine.filter.outside().load_mass, machine.plant.loadMass(), 0.05);
  for (int i = 0; i < kUavs; ++i) {
    EXPECT_NEAR(machine.filter.learnt().tension[i], machine.plant.tension(i), 0.5);
    EXPECT_NEAR(machine.filter.learnt().strength[i], machine.plant.thrustFactor(i), 0.02);
  }
}

TEST(JointFilter, ItDoesNotStartWhileSomethingMovesOrIsMissing)
{
  const Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  Plant         plant(vehicle, MODEL_FILE, kEverything);
  plant.reset(hover().state(0));
  Sensors   sensors(plant, vehicle, kEverything);
  JointPair filter(vehicle);
  for (int k = 0; k < 50; ++k) {
    Tick tick = measure(sensors, 0.002 * k, true);
    k % 2 == 0 ? tick.aircraft[1].fix.reset() : tick.load.reset();
    filter.step(tick);
    ASSERT_FALSE(filter.formation()) << k;
  }
  for (int k = 50; k < 100; ++k) {
    Tick tick = measure(sensors, 0.002 * k, true);
    tick.aircraft[3].fix->velocity.x() = 2.0;
    filter.step(tick);
    ASSERT_FALSE(filter.formation()) << k;
  }
  filter.step(measure(sensors, 0.2, true));
  EXPECT_TRUE(filter.formation());
}

// ------------------------------------------------------------------------------------------- the designs

TEST(Designs, WhatWasMadeIsReadAgainAndAFileThatIsBrokenIsMadeAnew)
{
  namespace fs = std::filesystem;
  const Vehicle  vehicle = Vehicle::load(VEHICLE_FILE);
  const fs::path folder = fs::temp_directory_path() / ("slung_load_designs_" + std::to_string(::getpid()));
  const auto     make = [&] { return whole::makeDesigns(vehicle, hover(), folder.string()); };
  const auto     files = [&] { return std::distance(fs::directory_iterator(folder), fs::directory_iterator()); };
  const auto     same = [](const whole::Designs& a, const whole::Designs& b) {
    return a.whole->gainAt(0).x == b.whole->gainAt(0).x && a.whole->gainAt(0, 1).d == b.whole->gainAt(0, 1).d && a.cut[2]->gainAt(0).x == b.cut[2]->gainAt(0).x &&
           a.dead[1]->at(0).x.load.p == b.dead[1]->at(0).x.load.p;
  };
  const auto first = make();
  EXPECT_EQ(files(), 9);
  EXPECT_TRUE(same(*first, *make()));
  for (const auto& entry : fs::directory_iterator(folder)) {
    fs::resize_file(entry.path(), fs::file_size(entry.path()) / 2);
  }
  EXPECT_TRUE(same(*first, *make()));
  EXPECT_EQ(files(), 9);
  fs::remove_all(folder);
}

// ------------------------------------------------------------------------------------------- the law

TEST(WholeLaw, ItHoversForAsLongAsItHasTo)
{
  Machine machine(kEverything, hover().state(0));
  machine.law.fly(whole::makeDesigns(machine.vehicle, hover(), "", false), 0);
  double worst = 0;
  machine.fly(30.0, [&] { worst = std::max(worst, machine.error(kThere)); });
  EXPECT_LT(worst, 0.05);
  EXPECT_FALSE(machine.law.left());
}

TEST(WholeLaw, JetsThatShakeAPianoAreNoStormAndDoNotDriveTheAircraftAway)
{
  using namespace whole;
  const Vehicle   vehicle = Vehicle::load(GRAND_FILE);
  const LoadShape shape = LoadShape::load(GRAND_FILE);
  // half way round a corner of 2.6 m: near enough to each other that their jets are on the piano
  HoldAsk ask{.attitude = Eigen::Quaterniond(Eigen::AngleAxisd(-std::numbers::pi / 4, Vec3::UnitZ()) * Eigen::AngleAxisd(std::numbers::pi / 2, Vec3::UnitX()) * vehicle.load_lies),
              .position = Vec3(0.8, 0.8, 3), .shape = shape, .room = Room::corner(2.6), .keep = 0.15};
  const RoomAirConfig windy{.shape = shape, .draft = 0.5, .turbulence = 0.25, .seed = 7};
  const auto          calm = std::make_shared<RoomAir>(vehicle, RoomAirConfig{.shape = shape});
  ask.air = [calm](const World& x) {
    const auto moving = [](const Body& b) { return Moving{b.p, b.v, b.q, b.w}; };
    AirScene   scene;
    scene.load = moving(x.load);
    for (int i = 0; i < kUavs; ++i) {
      scene.uav[i] = moving(x.uav[i]), scene.thrust[i] = x.push[i].thrust;
    }
    return calm->onLoad(scene);
  };
  const auto all = holds(vehicle, ask, 12, 1);
  ASSERT_FALSE(all.empty());
  const Hold& hold = *std::ranges::max_element(all, {}, [](const Hold& each) { return each.air.force.norm(); });
  Weights     weights = sailWeights();
  weights.load_p = weights.gentle;
  const auto  table = std::make_shared<const HoverTable>(vehicle, std::vector{HoverTable::Stop{0, hold.knot, {.force = hold.air.force}}}, weights);
  State       start = State::Zero();
  const Body& load = hold.knot.x.load;
  start.segment<3>(at::position) = load.p, start.segment<4>(at::attitude) << load.q.w(), load.q.vec();
  for (int i = 0; i < kUavs; ++i) {
    const Pull line = Model(vehicle).pull(load, hold.knot.x.uav[i], i, {});
    start.segment<3>(at::cable(i)) = line.direction, start[at::tension(i)] = line.tension;
  }
  Machine machine({.rotor_lag = true, .noise = true, .mismatch = true, .seed = 7, .harsh = harshWorld()}, start, vehicle, std::make_unique<RoomAir>(vehicle, windy), indoors());
  machine.law.fly(std::make_shared<Designs>(Designs{table, {}, {}}), 0);
  double wind = 0, squares = 0;
  long   count = 0;
  machine.fly(20.0, [&] {
    wind = std::max(wind, machine.filter.outside().wind.norm());
    for (int i = 0; i < kUavs; ++i) {
      squares += (machine.plant.uav(i).position - hold.knot.x.uav[i].p).squaredNorm() / kUavs;
    }
    ++count;
  });
  std::printf("wind %.2f m/s, aircraft off by %.1f cm RMS, air on the piano %.1f N\n", wind, 100 * std::sqrt(squares / static_cast<double>(count)), hold.air.force.norm());
  EXPECT_LT(wind, 1.0);
  EXPECT_LT(std::sqrt(squares / static_cast<double>(count)), 0.14);
}

TEST(WholeLaw, ThreeCarryTheLoadOnWhenACableBreaks)
{
  Effects effects = kEverything;
  effects.cut = Effects::Loss{2.0, 2};
  Machine machine(effects, hover().state(0));
  machine.law.fly(whole::makeDesigns(machine.vehicle, hover(), ""), 0);
  double worst = 0;
  machine.fly(12.0, [&] { worst = std::max(worst, machine.error(kThere)); });
  ASSERT_TRUE(machine.law.left());
  EXPECT_EQ(machine.law.left()->without, 2);
  EXPECT_FALSE(machine.law.left()->hangs);
  EXPECT_LT(machine.law.lostAt() - Machine::kHeld - 2.0, 0.2);
  EXPECT_LT(worst, 0.5);
  EXPECT_LT(machine.error(kThere), 0.15);
}

TEST(WholeLaw, FromOneFormationItGoesOverToAnother)
{
  const Vec3 other = kThere + Vec3(0.3, 0, 0.2);
  Machine    machine(kEverything, hover().state(0));
  machine.law.fly(whole::makeDesigns(machine.vehicle, hover(), "", false), 0);
  machine.fly(2.0);
  machine.law.fly(whole::makeDesigns(machine.vehicle, Plan::hover(machine.vehicle, other), "", false), 1e12, 2.0);
  EXPECT_LT((machine.law.reference(machine.now()).x.load.p - kThere).norm(), 1e-3) << "it does not jump";
  double tilt = 0;
  machine.fly(6.0, [&] {
    for (int i = 0; i < kUavs; ++i) {
      tilt = std::max(tilt, std::acos((machine.plant.uav(i).attitude * Vec3::UnitZ()).z()));
    }
  });
  EXPECT_LT(machine.error(other), 0.05);
  EXPECT_LT(tilt, 0.35);
}

}  // namespace
