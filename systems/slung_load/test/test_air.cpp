// The air against closed forms, and the simulator with the one air and the other.
#include "slung_load/air.h"
#include "slung_load/plan.h"
#include "slung_load/plant.h"

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>

namespace {

using namespace slung_load;

struct AirTest : ::testing::Test
{
  Vehicle       vehicle = Vehicle::load(VEHICLE_FILE);
  RoomAirConfig still{.shape = LoadShape::box({2.0, 1.5, 0.4}), .drag = 1.1, .jets = 0.0};
  AirScene      scene = [] {
    AirScene all;
    for (int i = 0; i < kUavs; ++i) {
      all.uav[i].position = Vec3(100.0 * (i + 1), 0, 0);  // far away
    }
    all.thrust.fill(54.0);
    return all;
  }();

  Push push(const RoomAirConfig& config) const
  {
    return RoomAir(vehicle, config).onLoad(scene);
  }
};

TEST_F(AirTest, StillAirDoesNothingAtAll)
{
  RoomAir air(vehicle, still);
  air.step(0.001);
  EXPECT_EQ(air.onLoad(scene).force.norm(), 0.0);
  EXPECT_EQ(air.onLoad(scene).torque.norm(), 0.0);
  EXPECT_EQ(air.flowAt(scene, 0).norm(), 0.0);
  EXPECT_EQ(air.onAircraft(scene, 0).force.norm(), 0.0);  // no walls
}

TEST_F(AirTest, AWindIntoAFacePressesAsOnAPlate)
{
  scene.wind = Vec3(0, 3.0, 0);
  for (const char* law : {"whole_wind", "normal_wind"}) {
    still.face_law = law;
    const Push p = this->push(still);
    EXPECT_NEAR(p.force.y(), 0.5 * vehicle.air_density * 1.1 * (2.0 * 0.4) * 9.0, 1e-9) << law;
    EXPECT_NEAR(p.torque.norm(), 0.0, 1e-9) << law;
  }
}

TEST_F(AirTest, OnItsSideItIsASail)
{
  scene.wind = Vec3(0, 1.0, 0);
  scene.load.attitude = Eigen::AngleAxisd(std::numbers::pi / 2, Vec3::UnitX());
  EXPECT_NEAR(this->push(still).force.y(), 0.5 * vehicle.air_density * 1.1 * (2.0 * 1.5), 1e-9);
}

TEST_F(AirTest, TheTwoLawsDifferWhereAWindBlowsAlongAFace)
{
  scene.load.attitude = Eigen::AngleAxisd(std::numbers::pi / 2, Vec3::UnitX());
  scene.wind = Vec3(0, 0.5, -5.0);  // a jet down along the side, and a little across
  still.face_law = "normal_wind";
  const double normal = this->push(still).force.y();
  still.face_law = "whole_wind";
  EXPECT_NEAR(this->push(still).force.y() / normal, std::hypot(0.5, 5.0) / 0.5, 1e-6);
}

TEST_F(AirTest, AFaceLawThatDoesNotExistIsRefusedAndSoIsALoadWithoutASize)
{
  still.face_law = "none";
  EXPECT_THROW(RoomAir(vehicle, still), std::invalid_argument);
  EXPECT_THROW(RoomAir(vehicle, RoomAirConfig{}), std::invalid_argument);
}

TEST_F(AirTest, JetsPressDownOnWhatIsBelowThem)
{
  still.jets = 1.0;
  scene.uav[0].position = Vec3(0, 0, 2.0);
  const Push middle = this->push(still);
  EXPECT_LT(middle.force.z(), -3.0);
  EXPECT_NEAR(middle.torque.norm(), 0.0, 1e-9);
  scene.uav[0].position = Vec3(0.8, 0, 2.0);
  EXPECT_GT(this->push(still).torque.y(), 0.5);  // that end goes down
  scene.uav[0].position = Vec3(0, 0, -2.0);
  EXPECT_EQ(this->push(still).force.norm(), 0.0);  // from below nothing comes
}

TEST_F(AirTest, AMovingLoadFeelsItsOwnWind)
{
  scene.load.velocity = Vec3(0, 0, 2.0);
  EXPECT_LT(this->push(still).force.z(), 0.0);
  scene.load.velocity.setZero();
  scene.load.rate = Vec3(1.0, 0, 0);
  EXPECT_LT(this->push(still).torque.x(), 0.0);  // it damps a turn
}

TEST_F(AirTest, TheDraftIsAsStrongAsAskedAndLasts)
{
  still.draft = 1.5, still.draft_time = 0.5, still.common = 0.5;
  RoomAir air(vehicle, still);
  double  squares = 0, later = 0, shared = 0;
  Vec3    before = air.draft(-1);
  constexpr int kSteps = 400000, kEvery = 100;  // 0.1 s
  for (int k = 1; k <= kSteps; ++k) {
    air.step(0.005);
    squares += air.draft(-1).squaredNorm() / kSteps;
    shared += air.draft(-1).dot(air.draft(2)) / kSteps;
    if (k % kEvery == 0) {
      later += before.dot(air.draft(-1)) * kEvery / kSteps;
      before = air.draft(-1);
    }
  }
  EXPECT_NEAR(std::sqrt(squares), 1.5, 0.05);
  EXPECT_NEAR(shared / squares, 0.5, 0.05);
  EXPECT_NEAR(later / squares, std::exp(-1.0), 0.05);  // 100 steps of 5 ms are one draft_time
}

TEST_F(AirTest, AJetShakesWhereItBlowsAndNowhereElse)
{
  still.jets = 1.0, still.turbulence = 0.25;
  scene.uav[0].position = Vec3(0, 0, 2.0);
  scene.uav[1].position = Vec3(0, 0, -1.0);  // in the jet of the first
  RoomAir      air(vehicle, still);
  const double mean = jetsAt(vehicle, scene, scene.uav[1].position, 1).norm();
  double       squares = 0;
  constexpr int kSteps = 100000;
  for (int k = 0; k < kSteps; ++k) {
    air.step(0.005);
    squares += std::pow(air.flowAt(scene, 1).y(), 2) / kSteps;
    ASSERT_LT(air.flowAt(scene, 2).norm(), 1e-3);  // a hundred metres away
  }
  EXPECT_NEAR(std::sqrt(squares) / mean, 0.25, 0.01);
}

TEST_F(AirTest, ShakingJetsPressMoreThanStillOnesAndTheMeanIsForetold)
{
  still.jets = 1.0, still.turbulence = 0.25, still.draft = 0.5;
  scene.load.attitude = Eigen::AngleAxisd(1.4, Vec3::UnitX());
  scene.uav[0].position = Vec3(0.6, 0.5, 2.0), scene.uav[1].position = Vec3(-0.7, -0.4, 1.8);
  for (const char* law : {"whole_wind", "normal_wind"}) {
    still.face_law = law;
    RoomAir       air(vehicle, still);
    const Push    said = air.meanOnLoad(scene), calm = air.onLoad(scene, {Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()});
    Push          mean;
    constexpr int kSteps = 60000;
    for (int k = 0; k < kSteps; ++k) {
      air.step(1.0);
      const Push now = air.onLoad(scene);
      mean.force += now.force / kSteps, mean.torque += now.torque / kSteps;
    }
    EXPECT_GT((mean.force - calm.force).norm(), 0.3) << law;
    EXPECT_LT((mean.force - said.force).norm(), 0.15 * (mean.force - calm.force).norm() + 0.05) << law;
    EXPECT_LT((mean.torque - said.torque).norm(), 0.15 * (mean.torque - calm.torque).norm() + 0.05) << law;
  }
}

TEST_F(AirTest, AWallDrawsAnAircraftThatIsNear)
{
  still.room = Room::passage(1.6);
  const RoomAir air(vehicle, still);
  const auto    at = [&](double y) {
    scene.uav[1].position = Vec3(0, y, 0);
    return air.onAircraft(scene, 1).force.y();
  };
  const double room = (1.6 - vehicle.span()) / 2, most = 0.1 * vehicle.uav_mass * vehicle.gravity;
  EXPECT_EQ(at(0.0), 0.0);
  EXPECT_GT(at(room - 0.05), 0.0);
  EXPECT_GT(at(room - 0.02), at(room - 0.05));
  EXPECT_NEAR(at(room), most, 1e-12);
  EXPECT_NEAR(at(room + 0.2), most, 1e-12);
  EXPECT_NEAR(at(-room + 0.05), -at(room - 0.05), 1e-12);
}

TEST_F(AirTest, InACornerEachWallDrawsAndItsInnerEdgeOnce)
{
  still.room = Room::corner(2.4);
  const RoomAir air(vehicle, still);
  const double  most = 0.1 * vehicle.uav_mass * vehicle.gravity, near = vehicle.span() / 2;
  const auto    at = [&](double x, double y) {
    scene.uav[1].position = Vec3(x, y, 0);
    return air.onAircraft(scene, 1).force;
  };
  EXPECT_LT((at(2.4 - near, 2.4 - near) - Vec3(most, most, 0)).norm(), 1e-9);  // both outer walls
  const double edge = near / std::numbers::sqrt2;
  EXPECT_LT((at(edge, edge) + most * Vec3(1, 1, 0).normalized()).norm(), 1e-9);
  EXPECT_EQ(at(1.2, 1.2).norm(), 0.0);
}

TEST_F(AirTest, TheSimulatorFliesTheSameWithTheAirThatItWouldMakeItself)
{
  const State   hover = Plan::hover(vehicle, {0, 0, 5}).state(0);
  const Effects effects{.rotor_lag = true, .wind = true, .harsh = harshWorld()};
  Plant         own(vehicle, MODEL_FILE, effects), given(vehicle, MODEL_FILE, effects, std::make_unique<PointAir>(vehicle, 1.0));
  own.reset(hover), given.reset(hover);
  std::array<Rotors, kUavs> thrusts;
  thrusts.fill(Rotors{12.0, 12.0, 12.0, 12.0});
  for (int k = 0; k < 300; ++k) {
    own.step(thrusts), given.step(thrusts);
  }
  EXPECT_EQ((own.formation() - given.formation()).norm(), 0.0);
}

TEST_F(AirTest, TheSimulatorAsksTheAirThatItIsGiven)
{
  struct Lift : Air
  {
    Push onLoad(const AirScene& /*scene*/) const override
    {
      return {Vec3(0, 0, 100.0), Vec3::Zero()};
    }
    Vec3 flowAt(const AirScene& /*scene*/, int /*uav*/) const override
    {
      return Vec3::Zero();
    }
  };
  Plant plant(vehicle, MODEL_FILE, {}, std::make_unique<Lift>());
  plant.reset(Plan::hover(vehicle, {0, 0, 5}).state(0));
  for (int k = 0; k < 100; ++k) {
    plant.step({});
  }
  EXPECT_GT(plant.formation()[at::velocity + 2], 2.0);
}

TEST_F(AirTest, TheRotorsHaveOneSize)
{
  EXPECT_NEAR(vehicle.span(), 0.834, 1e-3);
  EXPECT_NEAR(vehicle.discArea(), 0.350, 1e-3);
  std::ifstream     file(MODEL_FILE);
  const std::string model((std::istreambuf_iterator<char>(file)), {});
  EXPECT_NE(model.find("size=\"0.167 0.006\""), std::string::npos);
  EXPECT_NEAR(vehicle.rotor_radius, 0.167, 1e-12);
}

}  // namespace
