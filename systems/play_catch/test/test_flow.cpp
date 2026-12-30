// The planner that catches and throws in one motion, and the network that flies it.

#include "../learn/worlds.h"
#include "rally.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <future>
#include <limits>
#include <random>

namespace {

using namespace play_catch;

const Setup      kSetup = Setup::load(WORLD_FILE);
const Gains      kGains = Gains::load(FLIGHT_FILE);
const FlowTuning kFlow = FlowTuning::load(FLOW_FILE);

// --- the network

struct NetworkFile : ::testing::Test
{
  std::filesystem::path path = std::filesystem::path(::testing::TempDir()) / "play_catch_test.weights";
  Network               network{{2, 2, 1}};

  void SetUp() override
  {
    const std::array<float, 9> weights{1, 2, 3, 4, 0.5F, -0.5F, 2, -1, 0.25F};
    std::ranges::copy(weights, network.weights().begin());
  }
  void TearDown() override
  {
    std::filesystem::remove(path);
  }
};

TEST_F(NetworkFile, ComputesLayerByLayer)
{
  const std::array<float, 2> input{0.1F, -0.2F};
  const double               first = std::tanh(1 * 0.1 + 2 * -0.2 + 0.5), second = std::tanh(3 * 0.1 + 4 * -0.2 - 0.5);
  Network::Memory            memory;
  const auto                 output = network(input, memory);
  EXPECT_TRUE(memory.empty());
  ASSERT_EQ(output.size(), 1U);
  EXPECT_NEAR(output[0], 2 * first - second + 0.25, 1e-6);
  EXPECT_THROW(network(std::array<float, 3>{}, memory), std::invalid_argument);
}

/// One input, one value remembered, one output that says what is remembered.
Network remembering()
{
  Network                     network({1, 1}, 1);
  const std::array<float, 15> weights{0, 1, 0,                    // the output: of the input, of the memory, the offset
                                      0.5F, -1, 2, 0.3F, 0.7F, -0.4F,  // of the input, of the memory: reset, keep, new
                                      0.1F, 0.2F, -0.3F, 0.05F, -0.15F, 0.25F};
  std::ranges::copy(weights, network.weights().begin());
  return network;
}

TEST_F(NetworkFile, RemembersWhatItSaw)
{
  // the numbers of torch.nn.GRU(1, 1) with these weights
  const auto say = [](double x, double h) {
    const auto   gate = [](double value) { return 1 / (1 + std::exp(-value)); };
    const double reset = gate(0.5 * x + 0.1 + 0.3 * h + 0.05), keep = gate(-x + 0.2 + 0.7 * h - 0.15);
    return (1 - keep) * std::tanh(2 * x - 0.3 + reset * (-0.4 * h + 0.25)) + keep * h;
  };
  const Network   it = remembering();
  Network::Memory memory, other;
  double          expected = 0;
  for (const float x : {0.8F, -0.3F, 0.0F, 1.5F}) {
    expected = say(x, expected);
    EXPECT_NEAR(it(std::array<float, 1>{x}, memory)[0], expected, 1e-6);
  }
  EXPECT_NEAR(it(std::array<float, 1>{0.8F}, other)[0], say(0.8, 0), 1e-6);  // each has its own

  it.save(path);
  Network back = Network::load(path);
  EXPECT_EQ(back.memory(), 1);
  EXPECT_NEAR(back(std::array<float, 1>{0.8F}, memory)[0], say(0.8, expected), 1e-6);
}

TEST_F(NetworkFile, SurvivesTheFile)
{
  network.save(path);
  Network back = Network::load(path);
  EXPECT_EQ(back.sizes(), network.sizes());
  EXPECT_TRUE(std::ranges::equal(back.weights(), network.weights()));
}

TEST_F(NetworkFile, AFileThatIsNoneIsRefused)
{
  EXPECT_THROW(Network::load(path), std::runtime_error);  // there is none
  network.save(path);
  const auto size = std::filesystem::file_size(path);
  std::filesystem::resize_file(path, size - 4);
  EXPECT_THROW(Network::load(path), std::runtime_error);
  std::filesystem::resize_file(path, size + 4);
  EXPECT_THROW(Network::load(path), std::runtime_error);
  std::ofstream(path) << "a text, and no network";
  EXPECT_THROW(Network::load(path), std::runtime_error);
  network.weights()[3] = std::numeric_limits<float>::quiet_NaN();
  network.save(path);
  EXPECT_THROW(Network::load(path), std::runtime_error);
}

TEST(Miss, IsWhereABallPassesTheKid)
{
  Flight ball{kSetup.kid.chest(), {4, 0.5, -3}};
  ball.fly(kSetup, -0.2);
  const auto straight = missOf(kSetup, ball);
  ASSERT_TRUE(straight);
  EXPECT_LT(straight->norm(), 0.03);  // it slows down a little on the way
  ball.position += Vec3(0, 0.3, 0.3);
  const auto off = missOf(kSetup, ball);
  ASSERT_TRUE(off);
  EXPECT_NEAR(off->y(), 0.3, 0.02);
  EXPECT_NEAR(off->x(), 0.4, 0.03);  // 0.3 m too high, falling 3 m while it goes 4
  EXPECT_FALSE(missOf(kSetup, {kSetup.kid.chest(), {-4, 0, 1}}));  // the kid's own throw
  EXPECT_FALSE(missOf(kSetup, {kSetup.kid.chest() + Vec3(0, 3, 0), {4, 0, -3}}));
}

TEST(Worlds, AreOffAsFarAsTheyMay)
{
  play_catch::Setup same = anotherWorld(kSetup, 7, 0.0), file = kSetup;
  for (size_t k = 0; k < kGuesses; ++k) {
    EXPECT_DOUBLE_EQ(*guesses(same)[k], *guesses(file)[k]);
  }
  double least = 0, most = 0;
  for (unsigned seed = 0; seed < 200; ++seed) {
    const play_catch::Setup world = anotherWorld(kSetup, seed);
    for (const double off : howFarOff(kSetup, world)) {
      least = std::min(least, off);
      most = std::max(most, off);
    }
    EXPECT_GE(world.ball.mass, kSetup.ball.mass / 1.3 - 1e-9);
    EXPECT_LE(world.ball.mass, kSetup.ball.mass * 1.3 + 1e-9);
  }
  EXPECT_NEAR(least, -1, 0.02);
  EXPECT_NEAR(most, 1, 0.02);
}

TEST(Flow, ANetworkOfAnotherShapeIsRefused)
{
  EXPECT_THROW(FlowPlanner(kSetup, kFlow, Network({FlowPlanner::kSeen + 1, 8, FlowPlanner::kActions})), std::invalid_argument);
  EXPECT_THROW(FlowPlanner(kSetup, kFlow, Network({FlowPlanner::kSeen, 8, FlowPlanner::kActions - 1})), std::invalid_argument);
}

// --- the planner, told of a flight without a world

/// A throw that is met after a second; the aircraft are where they should be.
struct Told
{
  FlowPlanner planner;
  double      time{0};
  int         flights{1};
  double      meets{1.0};  ///< when the ball comes down

  FlowPlanner::Known known(bool flying, const Vec2& where = {0.3, 0.4}) const
  {
    FlowPlanner::Known known{.time = time, .ball = {.flying = flying, .flights = flights, .time = time}, .meet = std::nullopt, .aircraft = {}};
    const Motion       now = planner.course().at(time);
    known.ball.ball = {now.pose.middle - Vec3(0, 0, 0.5), Vec3(-1, 0, 0)};
    if (flying) {
      known.ball.ball.position = Vec3(kSetup.kid.at.x(), kSetup.kid.at.y(), kSetup.kid.hand_height);
      known.meet = Crossing{meets, where, 0.0025 * Eigen::Matrix2d::Identity()};
    }
    for (int i = 0; i < kAircraft; ++i) {
      known.aircraft[i].position = placeOf(kSetup, now.pose, i);
    }
    return known;
  }
  void step(bool flying, const Vec2& where = {0.3, 0.4})
  {
    planner.step(this->known(flying, where));
    time += FlowPlanner::kTick;
  }
  bool flows() const
  {
    return planner.phase() == FlowPlanner::Phase::kFlowing;
  }
};

FlowPlanner::Pilot saying(float value)
{
  return [value](const FlowPlanner::Known&, const FlowPlanner::Seen&, const FlowPlanner&) {
    FlowPlanner::Action action;
    action.fill(value);
    return action;
  };
}

TEST(Flow, IsAskedFromTheReleaseUntilTheBallHasLeft)
{
  Told told{{kSetup, kFlow, saying(0)}};
  told.flights = 0;
  told.step(false);
  EXPECT_FALSE(told.flows());
  told.flights = 1;
  told.step(true);
  EXPECT_TRUE(told.flows());
  while (told.time < 1.0) {
    told.step(true);
  }
  while (told.time < 1.8) {
    told.step(false);
  }
  EXPECT_TRUE(told.flows());
  ASSERT_TRUE(told.planner.landed());
  EXPECT_NEAR(*told.planner.landed(), 1.0, 0.03);
  told.flights = 2;
  for (int k = 0; k < 5; ++k) {
    told.step(true);
  }
  EXPECT_FALSE(told.flows());
  told.step(true);  // its own throw is not one to catch
  EXPECT_FALSE(told.flows());
}

/// After a throw as the network makes them it is braked as the configuration says and comes to a level stop. No emergency stop.
TEST(Flow, BrakesGentlyAfterTheThrow)
{
  const auto throws = [](const FlowPlanner::Known& known, const FlowPlanner::Seen&, const FlowPlanner& planner) {
    const Motion now = planner.course().at(known.time);
    Pose         wanted;  // 2.9 m/s forward and 1.9 m/s up after half a second, leaning ahead by 0.7
    if (known.time > 1.2) {
      const double s = std::min(1.0, (known.time - 1.2) / 0.5);
      wanted.middle = 12.0 * (s * Vec3(2.9, 0, 1.9) - now.velocity.middle);
      wanted.lean = 60.0 * (s * Vec2(0.7, 0) - now.pose.lean) - 14.0 * now.velocity.lean;
    }
    return FlowPlanner::toAction(now.acceleration, wanted);
  };
  Told told{{kSetup, kFlow, throws}};
  while (told.time < 1.0) {
    told.step(true, {-0.4, 0});
  }
  while (told.time < 1.86) {
    told.step(false);
  }
  told.flights = 2;
  while (told.flows()) {
    FlowPlanner::Known known = told.known(true);
    known.ball.ball.position = told.planner.course().at(told.time).pose.middle;
    told.planner.step(known);
    told.time += FlowPlanner::kTick;
  }
  ASSERT_LT(told.time, 2.1);
  const double begun = told.time - FlowPlanner::kTick;
  EXPECT_GT(told.planner.course().at(begun).velocity.middle.x(), 2.0);
  double stops = begun;
  while (told.planner.course().at(stops).velocity.middle.x() > 0.02) {
    stops += 0.01;
  }
  const double lean = told.planner.course().at(stops).pose.lean.x();
  EXPECT_GE(stops - begun, 0.95 * kFlow.brake_least);
  EXPECT_NEAR(lean, 0, 0.05);
}

/// What comes down beside the net is not flown on with.
TEST(Flow, ABallOnTheGroundIsNotInTheNet)
{
  Told told{{kSetup, kFlow, saying(0)}};
  while (told.time < 1.2) {
    told.step(true);
  }
  FlowPlanner::Known known = told.known(false);
  known.ball.ball.position = Vec3(0.3, 1.2, 0.1);
  told.planner.step(known);
  EXPECT_FALSE(told.flows());
}

/// Nor is one that touched the net once more on its way out: it does not begin at the kid.
TEST(Flow, OnlyWhatTheKidThrowsIsCaught)
{
  Told               told{{kSetup, kFlow, saying(0)}};
  FlowPlanner::Known known = told.known(true);
  known.ball.ball.position = kSetup.wait + Vec3(1.5, 0, 1);
  told.planner.step(known);
  EXPECT_FALSE(told.flows());
  known.ball.ball.position = Vec3(kSetup.kid.at.x(), kSetup.kid.at.y(), kSetup.kid.hand_height);
  told.planner.step(known);
  EXPECT_TRUE(told.flows());
}

/// How far its last throw went off the chest is what it is told with the next one.
TEST(Flow, IsToldHowItsLastThrowWent)
{
  std::array<float, 3> last{9, 9, 9};
  Told                 told{{kSetup, kFlow, [&](const FlowPlanner::Known&, const FlowPlanner::Seen& seen, const FlowPlanner&) {
                 std::copy_n(seen.end() - 3, 3, last.begin());
                 return FlowPlanner::Action{};
               }}};
  while (told.time < 1.0) {
    told.step(true);
  }
  while (told.time < 1.5) {
    told.step(false);
  }
  EXPECT_EQ(last, (std::array<float, 3>{0, 0, 0}));
  told.flights = 2;
  for (int k = 0; k < 40; ++k) {  // the last that is seen of it before it is lower than the chest is 0.3 m to the left of that
    FlowPlanner::Known known = told.known(true);
    known.ball.ball = {kSetup.kid.chest() + Vec3(0.08 * (k - 39), 0.3, 0.001), Vec3(4, 0, -3)};
    told.planner.step(known);
    told.time += FlowPlanner::kTick;
  }
  told.step(false);
  ASSERT_FALSE(told.flows());
  told.flights = 3;
  told.meets = told.time + 1.0;
  told.step(true);
  ASSERT_TRUE(told.flows());
  EXPECT_EQ(last[0], 1);
  EXPECT_NEAR(last[1], 0, 0.01);
  EXPECT_NEAR(last[2], 2 * 0.3, 0.01);
}

/// A ball that hops in the net has not been thrown.
TEST(Flow, AHopIsNoThrow)
{
  Told told{{kSetup, kFlow, saying(0)}};
  while (told.time < 1.0) {
    told.step(true);
  }
  told.step(false);
  told.flights = 2;
  for (int k = 0; k < 6; ++k) {
    told.step(true);
  }
  EXPECT_TRUE(told.flows());
}

TEST(Flow, GivesUpWhatItCannotCatchOrThrow)
{
  Told wide{{kSetup, kFlow, saying(0)}};
  wide.step(true, {0, 3});
  EXPECT_FALSE(wide.flows());

  Told missed{{kSetup, kFlow, saying(0)}};
  while (missed.time < 1.3) {
    missed.step(true);
  }
  EXPECT_TRUE(missed.flows());
  while (missed.time < 1.5) {
    missed.step(true);
  }
  EXPECT_FALSE(missed.flows());

  Told kept{{kSetup, kFlow, saying(0)}};
  while (kept.time < 1.0) {
    kept.step(true);
  }
  while (kept.time < 1.0 + kFlow.longest - 0.1) {
    kept.step(false);
  }
  EXPECT_TRUE(kept.flows());
  while (kept.time < 1.0 + kFlow.longest + 0.1) {
    kept.step(false);
  }
  EXPECT_FALSE(kept.flows());
}

TEST(Flow, ATrackerStartsAgain)
{
  Told told{{kSetup, kFlow, saying(0)}};
  told.flights = 9;
  while (told.time < 1.5) {
    told.step(true);
  }
  ASSERT_FALSE(told.flows());
  told.flights = 0;
  told.step(false);
  told.flights = 1;
  told.meets = told.time + 1.0;
  told.step(true);
  EXPECT_TRUE(told.flows());
}

/// The pilots that try the limits.
std::vector<std::pair<std::string, FlowPlanner::Pilot>> badPilots(unsigned randoms)
{
  std::vector<std::pair<std::string, FlowPlanner::Pilot>> pilots;
  for (const float value : {1.0F, -1.0F, 1e30F, std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()}) {
    pilots.emplace_back("always " + std::to_string(value), saying(value));
  }
  pilots.emplace_back("to the kid", [](const auto&, const auto&, const auto&) { return FlowPlanner::Action{1, 0, 0, 1, 0, 0}; });
  pilots.emplace_back("to the kid, leaning away", [](const auto&, const auto&, const auto&) { return FlowPlanner::Action{1, 0, 0, -1, 0, 1}; });
  for (unsigned seed = 0; seed < randoms; ++seed) {
    pilots.emplace_back("random " + std::to_string(seed), [random = std::mt19937(seed), k = 0, action = FlowPlanner::Action{}](const auto&, const auto&, const auto&) mutable {
      if (k++ % 10 == 0) {  // long enough to get somewhere
        std::ranges::generate(action, [&] { return std::uniform_real_distribution<float>(-1.5F, 1.5F)(random); });
      }
      return action;
    });
  }
  return pilots;
}

/// Whatever the network says, no aircraft is sent near the kid, to another aircraft or to the ground, and none jumps.
TEST(Flow, WhateverIsSaidTheLimitsHold)
{
  const double taut = tautRadius(kSetup);
  for (const auto& [name, pilot] : badPilots(40)) {
    SCOPED_TRACE(name);
    Told   told{{kSetup, kFlow, pilot}};
    double kid = 9, other = 9, low = 9, high = 0, radius = 0, jump = 0, fastest = 0, hardest = 0, lightest = 9;
    Pose   before = told.planner.course().at(0).pose;
    while (told.time < 6.0) {
      told.step(told.time < 1.0);
      for (int k = 1; k <= 10; ++k) {
        const Pose pose = told.planner.course().at(told.time - FlowPlanner::kTick + 0.002 * k).pose;
        jump = std::max(jump, (pose.middle - before.middle).norm());
        before = pose;
        radius = std::max(radius, pose.radius);
        for (int i = 0; i < kAircraft; ++i) {
          const Vec3 place = placeOf(kSetup, pose, i);
          kid = std::min(kid, (place.head<2>() - kSetup.kid.at).norm());
          other = std::min(other, (place - placeOf(kSetup, pose, (i + 1) % kAircraft)).norm());
          low = std::min(low, place.z());
          high = std::max(high, place.z());
        }
      }
      for (int i = 0; told.flows() && i < kAircraft; ++i) {
        const Vec3 force = pathOf(kSetup, told.planner.course(), i, told.time - 0.001, 0.02).knots[1].acceleration + Vec3(0, 0, kSetup.aircraft.gravity);
        hardest = std::max(hardest, force.norm());
        lightest = std::min(lightest, force.z());
      }
      fastest = std::max(fastest, told.planner.course().at(told.time).velocity.middle.norm());
    }
    EXPECT_GE(kid, 2.5);
    EXPECT_GE(other, 0.8);
    EXPECT_GE(low, 0.65);
    EXPECT_LE(high, 6.0);
    EXPECT_LE(radius, 1.41 * taut);  // beyond 1 they pull at a tight net
    EXPECT_LT(jump, 0.002 * 15);
    EXPECT_LT(fastest, 15);
    EXPECT_LT(hardest, 27);
    EXPECT_GT(lightest, 0.5);
  }
}

/// And the aircraft can follow: in the world, too, none comes near the kid.
TEST(Flow, WhateverIsSaidTheAircraftStayAwayFromTheKid)
{
  const auto                       pilots = badPilots(17);
  std::vector<std::future<double>> games;
  for (unsigned k = 0; k < pilots.size(); ++k) {
    games.push_back(std::async(std::launch::async, [&, k] {
      Game<FlowPlanner> game(kSetup, kGains, FlowPlanner(kSetup, kFlow, pilots[k].second), everything(k + 1));
      game.play(2, 20.0);
      double nearest = 9;
      for (const Score& score : game.kid.scores()) {
        nearest = std::min(nearest, score.nearest_kid);
      }
      return nearest;
    }));
  }
  for (unsigned k = 0; k < pilots.size(); ++k) {
    EXPECT_GE(games[k].get(), 2.5) << pilots[k].first;
  }
}

}  // namespace
