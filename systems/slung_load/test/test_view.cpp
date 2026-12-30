// The view's step without a bus: hypha::testing::StepHarness runs SlungLoadView::step() on the truth the test
// delivers. The parameter file is config/slung_load_view.toml.

#include <hypha/hypha.h>
#include <hypha/testing.h>

#include "slung_load/plan.h"
#include "slung_load/view.h"

#include <gtest/gtest.h>

#include <cmath>
#include <map>
#include <numbers>
#include <string>

namespace {

using namespace slung_load;
using hypha::Time;

constexpr int64_t kStart = 100'000'000'000;  // 100 s
constexpr int64_t kPeriod = 33'333'333;

hypha::CycleTime stepAt(int index)
{
  hypha::CycleTime time;
  time.now = Time::fromNanos(kStart + index * kPeriod);
  time.stamp = hypha::toRosTime(time.now);
  return time;
}

nav_msgs::Odometry odometry(const Vec3& position, const Eigen::Quaterniond& attitude)
{
  nav_msgs::Odometry o;
  o.pose.pose.position.x = position.x();
  o.pose.pose.position.y = position.y();
  o.pose.pose.position.z = position.z();
  o.pose.pose.orientation.w = attitude.w();
  o.pose.pose.orientation.x = attitude.x();
  o.pose.pose.orientation.y = attitude.y();
  o.pose.pose.orientation.z = attitude.z();
  return o;
}

slung_load_msgs::FormationState formationAt(double x, const std::array<Vec3, 4>& directions)
{
  slung_load_msgs::FormationState f;
  f.pose.position.x = x;
  f.pose.position.z = 5.0;
  f.pose.orientation.w = 1.0;
  for (int i = 0; i < kUavs; ++i) {
    f.cable_direction[i].x = directions[i].x();
    f.cable_direction[i].y = directions[i].y();
    f.cable_direction[i].z = directions[i].z();
  }
  return f;
}

const std::array<Vec3, 4> kDown{Vec3{0, 0, -1}, Vec3{0, 0, -1}, Vec3{0, 0, -1}, Vec3{0, 0, -1}};

class SlungLoadViewStep : public ::testing::Test
{
protected:
  void step()
  {
    harness.step(node, stepAt(index++));
  }

  /// The transforms of the last step, by child frame.
  std::map<std::string, geometry_msgs::Transform> transforms()
  {
    std::map<std::string, geometry_msgs::Transform> out;
    for (const auto& message : harness.sent(node.tf)) {
      for (const auto& t : message.transforms) {
        EXPECT_EQ(t.header.frame_id, "world");
        out[t.child_frame_id] = t.transform;
      }
    }
    return out;
  }

  hypha::ConfigContext         configuration{VIEW_CONFIG};
  SlungLoadView                node;
  hypha::testing::StepHarness  harness{node};
  int                          index{0};
};

TEST_F(SlungLoadViewStep, WithNothingArrivedThereIsNoTransformAndNoTrail)
{
  for (int i = 0; i < 60; ++i) {
    ASSERT_NO_THROW(step());
    EXPECT_TRUE(harness.sent(node.tf).empty());
    EXPECT_TRUE(harness.sent(node.trail).empty());
  }
}

TEST_F(SlungLoadViewStep, EachFrameComesAsSoonAsWhatItNeedsHasArrived)
{
  harness.set(node.uav2, odometry({1, 2, 3}, Eigen::Quaterniond::Identity()));
  step();
  auto t = transforms();
  ASSERT_EQ(t.size(), 1U);  // no formation: no load and no cable
  EXPECT_DOUBLE_EQ(t.at("uav2").translation.x, 1.0);
  EXPECT_DOUBLE_EQ(t.at("uav2").translation.z, 3.0);

  harness.set(node.formation, formationAt(-10.0, kDown));
  step();
  t = transforms();
  EXPECT_EQ(t.size(), 3U);
  EXPECT_DOUBLE_EQ(t.at("load").translation.x, -10.0);
  EXPECT_DOUBLE_EQ(t.at("load").rotation.w, 1.0);
  EXPECT_TRUE(t.contains("cable2"));
}

TEST_F(SlungLoadViewStep, ACableStartsAtTheHookOfATiltedAircraftAndPointsAlongItsDirection)
{
  const Eigen::Quaterniond tilted{Eigen::AngleAxisd(std::numbers::pi / 6, Vec3::UnitX())};
  const Vec3               position{2, -1, 8};
  std::array<Vec3, 4>      directions = kDown;
  directions[0] = Vec3{-1, -2, -2}.normalized();
  harness.set(node.uav1, odometry(position, tilted));
  harness.set(node.formation, formationAt(0.0, directions));
  step();
  const auto t = transforms();
  const auto c = t.at("cable1");
  // the hook is 0.15 m below the centre of mass: rolled by 30 degrees, it moves in +y
  EXPECT_NEAR(c.translation.x, 2.0, 1e-9);
  EXPECT_NEAR(c.translation.y, -1.0 + 0.15 * 0.5, 1e-9);
  EXPECT_NEAR(c.translation.z, 8.0 - 0.15 * std::sqrt(3.0) / 2, 1e-9);
  const Eigen::Quaterniond q{c.rotation.w, c.rotation.x, c.rotation.y, c.rotation.z};
  EXPECT_NEAR(q.norm(), 1.0, 1e-9);
  EXPECT_LT((q * Vec3::UnitZ() - directions[0]).norm(), 1e-9);
}

TEST_F(SlungLoadViewStep, ACableWithoutADirectionIsNotDrawn)
{
  harness.set(node.uav1, odometry({0, 0, 3}, Eigen::Quaterniond::Identity()));
  harness.set(node.formation, formationAt(0.0, {Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()}));
  step();
  const auto t = transforms();
  EXPECT_FALSE(t.contains("cable1"));
  EXPECT_TRUE(t.contains("load"));
}

TEST_F(SlungLoadViewStep, TheDescriptionAndThePlanAreSentOnce)
{
  step();
  ASSERT_EQ(harness.sent(node.robot_description).size(), 1U);
  const std::string urdf = harness.sent(node.robot_description)[0].data;
  for (const char* link : {"world", "load", "uav1", "uav4", "cable1", "cable4"}) {
    EXPECT_NE(urdf.find("<link name=\"" + std::string(link) + "\""), std::string::npos) << link;
  }
  ASSERT_EQ(harness.sent(node.plan).size(), 1U);
  const nav_msgs::Path path = harness.sent(node.plan)[0];
  EXPECT_EQ(path.header.frame_id, "world");
  const Plan plan = Plan::load(LOOP_PLAN);
  ASSERT_GT(path.poses.size(), 2U);
  EXPECT_NEAR(path.poses.front().pose.position.x, plan.state(0)[0], 1e-9);
  EXPECT_NEAR(path.poses.back().pose.position.x, plan.state(plan.duration())[0], 1e-9);
  EXPECT_NEAR(path.poses.back().pose.position.z, plan.state(plan.duration())[2], 1e-9);
  for (int i = 0; i < 100; ++i) {
    step();
    EXPECT_TRUE(harness.sent(node.robot_description).empty());
    EXPECT_TRUE(harness.sent(node.plan).empty());
  }
}

TEST_F(SlungLoadViewStep, TheTrailKeepsTheLastFifteenSecondsAndGoesOutAtFiveHertz)
{
  nav_msgs::Path last;
  int            sends = 0;
  for (int i = 0; i < 900; ++i) {  // 30 s
    harness.set(node.formation, formationAt(0.01 * i, kDown));
    step();
    for (const auto& path : harness.sent(node.trail)) {
      last = path;
      ++sends;
    }
  }
  EXPECT_NEAR(sends, 150, 2);
  EXPECT_EQ(last.header.frame_id, "world");
  EXPECT_NEAR(static_cast<double>(last.poses.size()), 450, 8);
  EXPECT_GT(last.poses.front().pose.position.x, 4.4);  // the first 15 s are gone
  EXPECT_GT(last.poses.back().pose.position.x, 8.9);
  EXPECT_DOUBLE_EQ(last.poses.back().pose.position.z, 5.0);
}

TEST_F(SlungLoadViewStep, ATrailThatDoesNotGrowIsNotSentAgain)
{
  harness.set(node.formation, formationAt(1.0, kDown));
  step();
  EXPECT_EQ(harness.sent(node.trail).size(), 1U);
  for (int i = 0; i < 60; ++i) {
    step();
    EXPECT_TRUE(harness.sent(node.trail).empty());
  }
}

}  // namespace
