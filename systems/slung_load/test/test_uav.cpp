// One aircraft: the motion it has to make so that its hook follows a path (against tools/slung_load/rotors.py,
// golden_motion.csv, with cables that do not stretch), its rotors, and its controller on a rigid body integrated here.
#include "slung_load/cell_watch.h"
#include "slung_load/formation_mpc.h"
#include "slung_load/plan.h"
#include "slung_load/uav_controller.h"
#include "support.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <functional>
#include <limits>
#include <cmath>
#include <numbers>
#include <random>
#include <utility>

namespace {

using namespace slung_load;

constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kDegree = std::numbers::pi / 180.0;

double angle(const Vec3& a, const Vec3& b)
{
  return std::atan2(a.cross(b).norm(), a.dot(b));
}

struct UavTest : ::testing::Test
{
  Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  Plan    loop = Plan::load(LOOP_PLAN);

  HookTrajectory path(int i, double start, double seconds) const
  {
    HookTrajectory result{start, 0.05, {}};
    for (int k = 0; k <= std::lround(seconds / 0.05); ++k) {
      result.knots.push_back(hookOf(vehicle, loop.state(start + k * 0.05), i, vehicle.still()));
    }
    return result;
  }
};

TEST_F(UavTest, ThePathOfAHookGoesOnBetweenItsKnots)
{
  const HookTrajectory hooks = path(1, 0.0, 13.0);
  for (double t = 0.5; t < 12.5; t += 0.0173) {
    const auto   knot = hooks.at(t);
    const double h = 1e-4;
    EXPECT_LT(((hooks.at(t + h).position - hooks.at(t - h).position) / (2 * h) - knot.velocity).norm(), 1e-4) << t;
    EXPECT_LT(((hooks.at(t + h).velocity - hooks.at(t - h).velocity) / (2 * h) - knot.acceleration).norm(), 0.02) << t;
    // the polynomial keeps to the dynamics between the knots as well
    const State x = FormationMpc::advance(loop.state(std::floor(t / 0.05) * 0.05), loop.input(t), std::fmod(t, 0.05), vehicle.still());
    EXPECT_LT((hookOf(vehicle, x, 1, vehicle.still()).acceleration - knot.acceleration).norm(), 0.4) << t;
  }
}

TEST_F(UavTest, TheWholeBodyMovesAsThePlannerChecked)
{
  std::vector<WholeBody> bodies(4, WholeBody(vehicle));
  for (int i = 0; i < 4; ++i) {
    bodies[i].follow(path(i, 0.0, 13.0));
  }
  int compared = 0;
  for (const auto& row : test::readCsv(GOLDEN_MOTION)) {
    if (row[0] < 0.5 || row[0] > 12.5) {
      continue;  // the ends: there the two ask for different things
    }
    const Motion motion = bodies[static_cast<int>(row[1])].at(row[0]);
    EXPECT_LT(angle(motion.up, {row[2], row[3], row[4]}), 0.4 * kDegree) << "t " << row[0] << " aircraft " << row[1];
    EXPECT_NEAR(motion.thrust, row[5], 1.0) << "t " << row[0] << " aircraft " << row[1];
    EXPECT_LT((motion.centre + motion.pull / vehicle.cable_stiffness - Vec3(row[6], row[7], row[8])).norm(), 2e-3) << "t " << row[0] << " aircraft " << row[1];
    ++compared;
  }
  EXPECT_GT(compared, 400);
}

TEST_F(UavTest, APathThatIsReplacedEveryStepGivesTheMotionOfTheWholePath)
{
  WholeBody whole(vehicle), pieces(vehicle);
  whole.follow(path(0, 0.0, 13.0));
  Vec3 last = Vec3::Zero();
  for (int k = 0; k < 12 * 500; ++k) {
    const double t = k * 0.002;
    if (k % 25 == 0) {
      const Vec3 before = pieces.empty() ? Vec3::Zero() : pieces.at(t).up;
      pieces.follow(path(0, t, 2.0));
      if (k > 0) {
        EXPECT_LT(angle(before, pieces.at(t).up), 0.01 * kDegree) << "a jump at " << t;
      }
    }
    const Motion motion = pieces.at(t);
    if (k > 0) {
      EXPECT_LT(angle(last, motion.up), 1.0 * kDegree) << t;
    }
    last = motion.up;
    if (t > 0.5) {
      EXPECT_LT(angle(motion.up, whole.at(t).up), 0.7 * kDegree) << t;
      EXPECT_LT((motion.centre - whole.at(t).centre).norm(), 3e-3) << t;
    }
  }
}

TEST_F(UavTest, RotorsMakeTheWrenchTheirPlacesGive)
{
  // more thrust on the left lifts the left side: that turns about +x. More at the front pitches up, about -y.
  EXPECT_GT(wrench(vehicle, {2, 2, 1, 1})[1], 0.1);
  EXPECT_LT(wrench(vehicle, {2, 1, 1, 2})[2], -0.1);
  EXPECT_NEAR(wrench(vehicle, {2, 1, 2, 1})[3], 2 * vehicle.yaw_ratio, 1e-12);
}

TEST_F(UavTest, AnAllocationWithinReachIsExact)
{
  const Eigen::Vector4d got = wrench(vehicle, allocate(vehicle, 45.0, {0.8, -1.1, 0.1}));
  EXPECT_LT((got - Eigen::Vector4d(45.0, 0.8, -1.1, 0.1)).norm(), 1e-9);
}

TEST_F(UavTest, AnAllocationOutOfReachGivesUpInOrder)
{
  std::mt19937                           random(1);
  std::uniform_real_distribution<double> thrust(-20, 160), torque(-8, 8), yaw(-3, 3);
  for (int n = 0; n < 2000; ++n) {
    const Eigen::Vector4d want(thrust(random), torque(random), torque(random), yaw(random));
    const Rotors          rotors = allocate(vehicle, want[0], want.tail<3>());
    for (double r : rotors) {
      ASSERT_GE(r, -1e-9);
      ASSERT_LE(r, vehicle.rotor_max + 1e-9);
    }
    const Eigen::Vector4d got = wrench(vehicle, rotors);
    // roll and pitch keep their direction always, and their size while the rotors have the range for it
    const double part = got.segment<2>(1).norm() / want.segment<2>(1).norm();
    ASSERT_LT((got.segment<2>(1) - part * want.segment<2>(1)).norm(), 1e-9);
    const double range = (std::abs(want[1]) + std::abs(want[2])) / (vehicle.arm / std::sqrt(2.0)) / 2;
    ASSERT_NEAR(part, std::min(1.0, vehicle.rotor_max / range), 1e-9);
    // the thrust is given up only for roll and pitch, never for yaw
    if (std::abs(got[0] - want[0]) > 1e-9) {
      const Rotors without = allocate(vehicle, want[0], {want[1], want[2], 0.0});
      ASSERT_NEAR(got[0], wrench(vehicle, without)[0], 1e-9);
    }
    ASSERT_LE(std::abs(got[3]), std::abs(want[3]) + 1e-9);
    ASSERT_GE(got[3] * want[3], -1e-9);
  }
}

/// A rigid body with a cable that pulls as its trajectory says.
struct Aircraft
{
  const Vehicle& vehicle;
  UavState       state;
  double         factor{1.0};         ///< of what the rotors give, against the file
  Vec3           wind{Vec3::Zero()};  ///< the force of it, N
  Vec3           specific_force{Vec3::Zero()};

  void step(const Rotors& thrusts, const Vec3& pull, double dt)
  {
    const Eigen::Vector4d force = factor * wrench(vehicle, thrusts);
    const Vec3 up = state.attitude * Vec3::UnitZ();
    const Vec3 acceleration = (force[0] * up + pull + wind) / vehicle.uav_mass - Vec3(0, 0, vehicle.gravity);
    const Vec3 momentum = vehicle.uav_inertia.cwiseProduct(state.rate);
    const Vec3 torque = force.tail<3>() + vehicle.uav_hook.cross(state.attitude.conjugate() * pull) - state.rate.cross(momentum);
    specific_force = state.attitude.conjugate() * (acceleration + Vec3(0, 0, vehicle.gravity));
    state.velocity += dt * acceleration;
    state.position += dt * state.velocity;
    state.rate += dt * torque.cwiseQuotient(vehicle.uav_inertia);
    const Vec3 turn = dt * state.rate;
    state.attitude = (state.attitude * Eigen::Quaterniond(Eigen::AngleAxisd(turn.norm(), turn.normalized()))).normalized();
  }
  Felt felt(const Rotors& thrusts) const
  {
    Felt result{specific_force, {}};
    std::ranges::transform(thrusts, result.rotor_speeds.begin(), [&](double thrust) { return vehicle.speedOf(thrust); });
    return result;
  }
};

double heading(const UavState& state)
{
  const Vec3 nose = state.attitude * Vec3::UnitX();
  return std::atan2(nose.y(), nose.x());
}

constexpr UavGains kGains{8.0, 5.0, 220.0, 26.0, 4.0, 4.0};

TEST_F(UavTest, NothingIsCommandedBeforeATrajectory)
{
  UavController controller(vehicle, kGains);
  EXPECT_FALSE(controller.step(0.0, {}, 5.0).has_value());
}

/// Hovers aircraft 0 with rotors that are weak or strong, in wind; how far it ends from where it should be.
double hoverError(const Vehicle& vehicle, double factor, const Vec3& wind, double pulls_more, bool cell = true)
{
  const auto     knot = hookOf(vehicle, Plan::hover(vehicle, {0, 0, 5}).state(0), 0, vehicle.still());
  HookTrajectory still{0.0, 0.05, {knot, knot}};
  WholeBody      body(vehicle);
  body.follow(still);
  const Motion  want = body.at(0.0);
  UavController controller(vehicle, kGains);
  controller.follow(still);
  Aircraft   aircraft{vehicle, {want.centre, Vec3::Zero(), Eigen::Quaterniond::FromTwoVectors(Vec3::UnitZ(), want.up), Vec3::Zero()}, factor, wind};
  Rotors     thrusts{};
  const Vec3 pull = (want.pull.norm() + pulls_more) * want.pull.normalized();
  for (int k = 0; k < 10000; ++k) {
    std::optional<Felt> felt;
    if (k > 0) {
      felt = aircraft.felt(thrusts);
    }
    thrusts = controller.step(k * 0.001, aircraft.state, cell ? std::optional(pull.norm()) : std::nullopt, felt).value();
    aircraft.step(thrusts, pull, 0.001);
  }
  return (aircraft.state.position - want.centre).norm();
}

TEST_F(UavTest, WeakRotorsAndWindDoNotMoveAHover)
{
  EXPECT_LT(hoverError(vehicle, 0.95, Vec3::Zero(), 0), 0.005);
  EXPECT_LT(hoverError(vehicle, 1.05, Vec3::Zero(), 0), 0.005);
  EXPECT_LT(hoverError(vehicle, 1.0, Vec3(1.0, -0.5, 0), 0), 0.005);
  EXPECT_LT(hoverError(vehicle, 0.95, Vec3(-1.0, 1.0, 0.3), 0), 0.01);
}

TEST_F(UavTest, ACableThatPullsMoreThanPlannedIsStillGivenWayTo)
{
  EXPECT_NEAR(hoverError(vehicle, 1.0, Vec3::Zero(), 2.0), 2.0 / (vehicle.uav_mass * kGains.position), 0.01);
}

// Else what the cable pulls more would be taken for wind, and held against.
TEST_F(UavTest, AlsoWithoutALoadCell)
{
  EXPECT_NEAR(hoverError(vehicle, 1.0, Vec3::Zero(), 2.0, false), 2.0 / (vehicle.uav_mass * kGains.position), 0.02);
}

TEST_F(UavTest, ItFliesItsPartOfTheLoop)
{
  for (int i = 0; i < 4; ++i) {
    UavController        controller(vehicle, kGains);
    const HookTrajectory way = path(i, 0.0, 13.0);
    controller.follow(way);
    WholeBody body(vehicle);
    body.follow(way);
    const Motion start = body.at(0.0);
    Aircraft aircraft{vehicle, {start.centre, start.velocity, Eigen::Quaterniond::FromTwoVectors(Vec3::UnitZ(), start.up), Vec3::Zero()}};
    double worst = 0, worst_tilt = 0;
    for (int k = 0; k < 13000; ++k) {
      const double t = k * 0.001;
      const Motion want = body.at(t);
      const auto   rotors = controller.step(t, aircraft.state, want.pull.norm());
      ASSERT_TRUE(rotors.has_value());
      aircraft.step(*rotors, want.pull, 0.001);
      worst = std::max(worst, (aircraft.state.position - body.at(t + 0.001).centre).norm());
      worst_tilt = std::max(worst_tilt, angle(aircraft.state.attitude * Vec3::UnitZ(), want.up));
    }
    EXPECT_LT(worst, 0.035) << "aircraft " << i;
    EXPECT_LT(worst_tilt, 4 * kDegree) << "aircraft " << i;
  }
}

// What the controller asks of the rotors is linear in the rate of turning, but for the gyroscopic torque w x J w: what is left
// of two rates together, less each alone, is that torque.
TEST_F(UavTest, ItCountsOnTheGyroscopicTorque)
{
  UavController controller(vehicle, kGains);
  const auto    knot = hookOf(vehicle, Plan::hover(vehicle, {0, 0, 5}).state(0), 0, vehicle.still());
  controller.follow({0.0, 0.05, {knot, knot}});
  WholeBody body(vehicle);
  body.follow({0.0, 0.05, {knot, knot}});
  const Motion want = body.at(0.0);
  const auto   torque = [&](const Vec3& rate) {
    const UavState state{want.centre, Vec3::Zero(), Eigen::Quaterniond::FromTwoVectors(Vec3::UnitZ(), want.up), rate};
    return Vec3(wrench(vehicle, *controller.step(0.0, state, want.pull.norm())).tail<3>());
  };
  const Vec3 y(0, 0.4, 0), z(0, 0, 0.4), both = y + z;
  const Vec3 left = torque(both) - torque(y) - torque(z) + torque(Vec3::Zero());
  const Vec3 gyroscopic = both.cross(vehicle.uav_inertia.cwiseProduct(both));
  ASSERT_GT(gyroscopic.norm(), 1e-4);
  EXPECT_LT((left - gyroscopic).norm(), 0.01 * gyroscopic.norm());
}

TEST_F(UavTest, ItCountersTheTorqueOfTheCableAsMeasured)
{
  UavController controller(vehicle, kGains);
  const auto    knot = hookOf(vehicle, Plan::hover(vehicle, {0, 0, 5}).state(0), 0, vehicle.still());
  controller.follow({0.0, 0.05, {knot, knot}});
  WholeBody body(vehicle);
  body.follow({0.0, 0.05, {knot, knot}});
  const Motion   want = body.at(0.0);
  const UavState state{want.centre, Vec3::Zero(), Eigen::Quaterniond::FromTwoVectors(Vec3::UnitZ(), want.up), Vec3::Zero()};
  const Vec3     more = 5.0 * (state.attitude.conjugate() * want.pull.normalized());
  const Vec3     change = (wrench(vehicle, *controller.step(0.0, state, want.pull.norm() + 5.0)) -
                       wrench(vehicle, *controller.step(0.0, state, want.pull.norm()))).tail<3>();
  ASSERT_GT(vehicle.uav_hook.cross(more).norm(), 0.05);
  EXPECT_LT((change + vehicle.uav_hook.cross(more)).norm(), 1e-3);
}

TEST_F(UavTest, ItComesBackFromBesideAndTilted)
{
  const Plan     hover = Plan::hover(vehicle, {0, 0, 5});
  HookTrajectory still{0.0, 0.05, {hookOf(vehicle, hover.state(0), 0, vehicle.still()), hookOf(vehicle, hover.state(0), 0, vehicle.still())}};
  UavController  controller(vehicle, kGains);
  controller.follow(still);
  WholeBody body(vehicle);
  body.follow(still);
  const Motion want = body.at(0.0);
  Aircraft aircraft{vehicle, {want.centre + Vec3(0.1, -0.05, 0.05), Vec3::Zero(),
                              Eigen::Quaterniond(Eigen::AngleAxisd(20 * kDegree, Vec3(1, 1, 0).normalized())), Vec3::Zero()}};
  for (int k = 0; k < 4000; ++k) {
    aircraft.step(*controller.step(k * 0.001, aircraft.state, want.pull.norm()), want.pull, 0.001);
  }
  EXPECT_LT((aircraft.state.position - want.centre).norm(), 1e-3);
  EXPECT_LT(angle(aircraft.state.attitude * Vec3::UnitZ(), want.up), 0.1 * kDegree);
}

TEST_F(UavTest, ItTurnsItsNoseBackInHoverAndLeavesItWhenSteep)
{
  const Plan     hover = Plan::hover(vehicle, {0, 0, 5});
  HookTrajectory still{0.0, 0.05, {hookOf(vehicle, hover.state(0), 2, vehicle.still()), hookOf(vehicle, hover.state(0), 2, vehicle.still())}};
  UavController  controller(vehicle, kGains);
  controller.follow(still);
  WholeBody body(vehicle);
  body.follow(still);
  const Motion want = body.at(0.0);
  const Eigen::Quaterniond turned(Eigen::AngleAxisd(40 * kDegree, Vec3::UnitZ()));
  Aircraft aircraft{vehicle, {want.centre, Vec3::Zero(), turned, Vec3::Zero()}};
  for (int k = 0; k < 6000; ++k) {
    aircraft.step(*controller.step(k * 0.001, aircraft.state, want.pull.norm()), want.pull, 0.001);
  }
  EXPECT_LT(std::abs(heading(aircraft.state)), 1 * kDegree);

  const UavState steep{want.centre, Vec3::Zero(), Eigen::Quaterniond(Eigen::AngleAxisd(60 * kDegree, Vec3::UnitX())) * turned, Vec3::Zero()};
  // no torque about z is asked for: opposite pairs of rotors push alike
  const Rotors rotors = *controller.step(6.0, steep, 0.0);
  EXPECT_NEAR(rotors[0] + rotors[2], rotors[1] + rotors[3], 1e-6);
}

TEST_F(UavTest, ItLeavesATrajectoryForTheNextWhenThatOneStarts)
{
  const Plan     here = Plan::hover(vehicle, {0, 0, 5}), there = Plan::hover(vehicle, {0, 0, 6});
  const auto     knot = [&](const Plan& plan) { return hookOf(vehicle, plan.state(0), 0, vehicle.still()); };
  UavController  controller(vehicle, kGains);
  controller.follow({0.0, 0.05, {knot(here), knot(here)}});
  WholeBody body(vehicle);
  body.follow({0.0, 0.05, {knot(here), knot(here)}});
  const UavState state{body.at(0.0).centre, Vec3::Zero(), Eigen::Quaterniond::Identity(), Vec3::Zero()};
  const auto     total = [&](double t) {
    const Rotors r = *controller.step(t, state, 5.6);
    return r[0] + r[1] + r[2] + r[3];
  };
  const double before = total(0.0);
  controller.follow({0.1, 0.05, {knot(there), knot(there)}});
  EXPECT_NEAR(total(0.09), before, 0.05);
  EXPECT_GT(total(0.1), before + 5.0);
}

// ------------------------------------------------------------------------------------------- without the MPC

/// The path of the hook of aircraft 0 in the hover with the load at @p load, which stands from @p start on.
HookTrajectory standing(const Vehicle& vehicle, const Vec3& load, double start)
{
  return ownPath(vehicle, Plan::hover(vehicle, load), start, 0);
}

TEST_F(UavTest, GoingOverStartsOnOnePathAndEndsOnTheOther)
{
  const HookTrajectory from = path(0, 0.0, 6.0), to = path(0, 0.3, 13.0);
  const HookTrajectory over = goOver(from, to, 5.013, 1.4);
  EXPECT_DOUBLE_EQ(over.start, 5.013);
  EXPECT_GE(over.end(), to.end());
  const auto expectSame = [&](const HookTrajectory& other, double time) {
    EXPECT_LT((over.at(time).position - other.at(time).position).norm(), 1e-3) << time;
    EXPECT_LT((over.at(time).velocity - other.at(time).velocity).norm(), 1e-2) << time;
    EXPECT_LT((over.at(time).acceleration - other.at(time).acceleration).norm(), 0.2) << time;
    EXPECT_LT((over.at(time).pull - other.at(time).pull).norm(), 0.2) << time;
  };
  expectSame(from, 5.013);
  expectSame(to, 6.5);
  expectSame(to, 9.0);
  // in between it is one motion: its velocity is that of its position, and so on
  for (double time = 5.02; time < 6.6; time += 0.013) {
    const double h = 1e-4;
    EXPECT_LT(((over.at(time + h).position - over.at(time - h).position) / (2 * h) - over.at(time).velocity).norm(), 1e-2) << time;
    EXPECT_LT(((over.at(time + h).velocity - over.at(time - h).velocity) / (2 * h) - over.at(time).acceleration).norm(), 0.1) << time;
  }
}

/// Flies aircraft 0, with its cable pulling as planned, and gives how far its hook is from @p where at the end.
struct Alone : UavTest
{
  UavController controller{vehicle, kGains};
  Aircraft      aircraft{vehicle, {}};
  double        now{0};

  void put(const HookTrajectory& at)
  {
    WholeBody body(vehicle);
    body.follow(at);
    const Motion start = body.at(at.start);
    aircraft.state = {start.centre, start.velocity, Eigen::Quaterniond::FromTwoVectors(Vec3::UnitZ(), start.up), Vec3::Zero()};
  }
  void fly(double seconds, const Vec3& pull)
  {
    for (const double end = now + seconds; now < end - 1e-9; now += 0.001) {
      aircraft.step(controller.step(now, aircraft.state, pull.norm()).value(), pull, 0.001);
    }
  }
  Vec3 hook() const
  {
    return aircraft.state.position + aircraft.state.attitude * vehicle.uav_hook;
  }
};

TEST_F(Alone, WithoutANewPathForHalfASecondItFliesItsOwn)
{
  const HookTrajectory sent = standing(vehicle, {0, 0, 5}, 0.0), own = standing(vehicle, {1, 0, 5}, 0.0);
  const Vec3           pull = sent.knots[0].pull, was = sent.knots[0].position - pull / vehicle.cable_stiffness;
  put(sent);
  controller.follow(sent);
  controller.own(own);
  fly(0.45, pull);
  EXPECT_FALSE(controller.alone());
  EXPECT_LT((hook() - was).norm(), 0.01);
  fly(4.0, pull);
  EXPECT_TRUE(controller.alone());
  EXPECT_LT((hook() - was - Vec3(1, 0, 0)).norm(), 0.02);

  // another order while it is alone
  controller.own(standing(vehicle, {1, 1, 5}, 0.0));
  fly(4.0, pull);
  EXPECT_TRUE(controller.alone());
  EXPECT_LT((hook() - was - Vec3(1, 1, 0)).norm(), 0.02);

  // and a path again
  controller.follow(standing(vehicle, {1, 1, 5}, now + 0.05));
  fly(0.1, pull);
  EXPECT_FALSE(controller.alone());
}

TEST_F(Alone, WithPathsThatKeepComingItsOwnDoesNotCount)
{
  const HookTrajectory sent = standing(vehicle, {0, 0, 5}, 0.0);
  const Vec3           pull = sent.knots[0].pull;
  put(sent);
  controller.own(standing(vehicle, {3, 0, 5}, 0.0));
  for (int k = 0; k < 40; ++k) {
    controller.follow(standing(vehicle, {0, 0, 5}, now));
    fly(0.05, pull);
    ASSERT_FALSE(controller.alone());
  }
  EXPECT_LT((hook() - sent.knots[0].position + pull / vehicle.cable_stiffness).norm(), 0.01);
}

// As from an MPC that was stopped in the middle of a solve and goes on seconds later.
TEST_F(Alone, APathThatIsOldIsNotFlown)
{
  const HookTrajectory sent = standing(vehicle, {0, 0, 5}, 0.0);
  const Vec3           pull = sent.knots[0].pull;
  put(sent);
  controller.follow(sent);
  controller.own(standing(vehicle, {0, 0, 5}, 0.0));
  fly(3.0, pull);
  ASSERT_TRUE(controller.alone());
  controller.follow(standing(vehicle, {2, 0, 5}, 1.0));
  fly(0.4, pull);
  EXPECT_TRUE(controller.alone());
  EXPECT_LT((hook() - sent.knots[0].position + pull / vehicle.cable_stiffness).norm(), 0.01);
}

TEST_F(Alone, WithoutItsOwnItStaysOnTheLast)
{
  const HookTrajectory sent = standing(vehicle, {0, 0, 5}, 0.0);
  put(sent);
  controller.follow(sent);
  fly(3.0, sent.knots[0].pull);
  EXPECT_FALSE(controller.alone());
  EXPECT_LT((hook() - sent.knots[0].position + sent.knots[0].pull / vehicle.cable_stiffness).norm(), 0.01);
}

// It has to come out of what it is given, not to begin a flight nobody ordered.
TEST_F(Alone, ItsOwnPathDoesNotStartIt)
{
  controller.own(standing(vehicle, {0, 0, 5}, 0.0));
  for (int k = 0; k < 1000; ++k) {
    ASSERT_FALSE(controller.step(k * 0.002, {Vec3::Zero(), Vec3::Zero(), Eigen::Quaterniond::Identity(), Vec3::Zero()}, 5.0));
  }
}

// A path far below asks for more than a free fall. Turned over, an aircraft would not come back.
TEST_F(UavTest, ItNeverPushesItselfDown)
{
  HookTrajectory below{0.0, 0.05, {}};
  below.knots.assign(41, {Vec3(0, 0, 1), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()});
  UavController controller(vehicle, kGains);
  controller.follow(below);
  const auto torque = [&](const Vec3& place) {
    const Rotors          rotors = *controller.step(0.0, {place, Vec3::Zero(), Eigen::Quaterniond::Identity(), Vec3::Zero()}, 0.0);
    const Eigen::Vector4d got = wrench(vehicle, rotors);
    EXPECT_GT(got[0], 5.0);
    return got.segment<2>(1).norm();
  };
  EXPECT_LT(torque({0, 0, 6}), 0.1);
  // nor beside and far below does it want to be further than 80 degrees from upright
  const double most = kGains.tilt * 80 * kDegree * vehicle.uav_inertia.x();
  EXPECT_LE(torque({0.5, 0, 6}), most + 0.1);
}

/// Hanging on a cable, or climbing on one, with rotors that are not those of the file.
struct WatchTest : UavTest
{
  CellWatch watch{vehicle};
  double    time{0.0}, factor{0.95};

  /// @p seconds in which the cable pulls with @p pull and the cell says @p says; how long it was believed.
  double fly(double seconds, const Vec3& pull, const std::function<double(double)>& says)
  {
    double believed = 0;
    for (double end = time + seconds; time < end; time += 0.002) {
      const double thrust = 45.0 + 15 * std::sin(3 * time);
      Felt         felt{(Vec3(0, 0, factor * thrust) + pull) / vehicle.uav_mass, {}};
      felt.rotor_speeds.fill(vehicle.speedOf(thrust / 4));
      believed += watch.believes(time, says(pull.norm()), felt, 0.0) ? 0.002 : 0.0;
    }
    return believed;
  }
  static double honest(double pull)
  {
    return pull;
  }
};

TEST_F(WatchTest, AnHonestCellIsBelieved)
{
  EXPECT_NEAR(fly(5, {1, 2, -5}, honest), 5, 0.003);
  EXPECT_NEAR(fly(2, {5, -8, -20}, honest), 2, 0.003);
  EXPECT_NEAR(fly(2, {0, 0, 0}, honest), 2, 0.003);  // the cable is slack
}

TEST_F(WatchTest, ALieIsNoticedWithinAFewSamplesAndForgottenAfterHalfASecond)
{
  const std::vector<std::function<double(double)>> lies{[](double) { return 0.0; }, [](double pull) { return 2 * pull; },
                                                        [](double pull) { return pull / 2; }, [](double pull) { return pull + 8; }};
  fly(5, {1, 2, -5}, honest);
  for (const auto& lie : lies) {
    EXPECT_LT(fly(10, {3, 2, -14}, lie), 0.05);
    const double believed = fly(1, {3, 2, -14}, honest);
    EXPECT_GT(believed, 0.35);
    EXPECT_LT(believed, 0.55);
  }
}

// Nobody knows at first how strong the rotors are. That is no fault of the cell.
TEST_F(WatchTest, RotorsThatAreFarFromTheFileAreLearntBeforeTheCellIsJudged)
{
  for (const double off : {0.85, 1.15}) {
    watch = CellWatch(vehicle);
    factor = off;
    EXPECT_NEAR(fly(2, {1, 2, -5}, honest), 2, 0.003) << off;
    EXPECT_NEAR(fly(2, {5, -8, -20}, honest), 2, 0.003) << off;
    EXPECT_LT(fly(2, {5, -8, -20}, [](double) { return 0.0; }), 0.05) << off;
  }
}

TEST_F(WatchTest, ACellThatDriftsIsNotTakenForRotorsThatChange)
{
  fly(5, {1, 2, -5}, honest);
  const double start = time;
  EXPECT_LT(fly(60, {1, 2, -5}, [&](double pull) { return pull + 0.3 * (time - start); }), 20);  // at 6 N
}

TEST_F(WatchTest, AnAccelerometerThatSaysNothingSensibleIsNoFaultOfTheCell)
{
  const Felt nothing{Vec3(kNan, 0, 0), {}};
  fly(5, {1, 2, -5}, honest);
  EXPECT_TRUE(watch.believes(time, 5.5, nothing, 0.0));
  fly(1, {1, 2, -5}, [](double) { return 0.0; });
  EXPECT_FALSE(watch.believes(time, 5.5, nothing, 0.0));
}

TEST_F(WatchTest, OneSampleThatCannotBeIsNoLie)
{
  fly(5, {1, 2, -5}, honest);
  bool once = true;  // as when a cable snaps tight: the cell has it a sample before the accelerometer
  EXPECT_NEAR(fly(1, {1, 2, -5}, [&](double pull) { return std::exchange(once, false) ? pull + 60 : pull; }), 1, 0.003);
  once = true;
  EXPECT_NEAR(fly(1, {1, 2, -5}, [&](double pull) { return std::exchange(once, false) ? std::nan("") : pull; }), 0.998, 0.003);
}

TEST_F(UavTest, ASlackCableAndAnUpsideDownAircraftGiveFiniteCommands)
{
  UavController  controller(vehicle, kGains);
  HookTrajectory slack = path(0, 6.0, 2.0);
  for (auto& knot : slack.knots) {
    knot.pull.setZero();
  }
  controller.follow(slack);
  const Rotors rotors = *controller.step(6.0, {slack.knots[0].position, Vec3::Zero(), Eigen::Quaterniond(0, 1, 0, 0), Vec3::Zero()}, 0.0);
  for (double r : rotors) {
    EXPECT_TRUE(std::isfinite(r));
  }
}

}  // namespace
