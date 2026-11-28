// The libraries of upstream, one at a time and without a node: the footprint helpers, the costmap and
// its layers read from a parameter file, navfn, and the rollout planner.

#include <hypha/hypha.h>

#include "base_local_planner/trajectory_planner_ros.h"
#include "costmap_2d/costmap_2d_ros.h"
#include "costmap_2d/cost_values.h"
#include "costmap_2d/footprint.h"
#include "navfn/navfn_ros.h"
#include "parameter_file.h"
#include "world.h"

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <string>
#include <vector>

namespace {

using move_base_test::Pose;

geometry_msgs::PoseStamped poseAt(double x, double y, double yaw = 0.0)
{
    geometry_msgs::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.orientation = move_base::Transform::fromPlanar(0.0, 0.0, yaw).toMsg().rotation;
    return pose;
}

// ---- footprints

TEST(Footprint, ARadiusMakesSixteenPointsOnACircle)
{
    const auto points = costmap_2d::makeFootprintFromRadius(0.5);
    ASSERT_EQ(points.size(), 16U);
    for (const auto& point : points) {
        EXPECT_NEAR(std::hypot(point.x, point.y), 0.5, 1e-12);
    }
}

TEST(Footprint, AStringIsAListOfPairs)
{
    std::vector<geometry_msgs::Point> points;
    ASSERT_TRUE(costmap_2d::makeFootprintFromString("[[0.3, 0.2], [-0.3, 0.2], [-0.3, -0.2], [0.3, -0.2]]", points));
    ASSERT_EQ(points.size(), 4U);
    EXPECT_FLOAT_EQ(static_cast<float>(points[1].x), -0.3F);
    EXPECT_FLOAT_EQ(static_cast<float>(points[2].y), -0.2F);

    std::vector<geometry_msgs::Point> bad;
    EXPECT_FALSE(costmap_2d::makeFootprintFromString("[[1, 2], [3, 4]]", bad));      // two points are no footprint
    EXPECT_FALSE(costmap_2d::makeFootprintFromString("[[1, 2, 3], [3, 4], [5, 6]]", bad));  // not pairs
    EXPECT_FALSE(costmap_2d::makeFootprintFromString("[[1, 2], [3, x], [5, 6]]", bad));
}

TEST(Footprint, PaddingMovesEachPointAwayFromTheCenter)
{
    std::vector<geometry_msgs::Point> points;
    ASSERT_TRUE(costmap_2d::makeFootprintFromString("[[1, 1], [-1, 1], [-1, -1], [1, -1]]", points));
    costmap_2d::padFootprint(points, 0.25);
    EXPECT_FLOAT_EQ(static_cast<float>(points[0].x), 1.25F);
    EXPECT_FLOAT_EQ(static_cast<float>(points[2].y), -1.25F);
}

TEST(Footprint, ATransformedFootprintIsTurnedAndMoved)
{
    std::vector<geometry_msgs::Point> points;
    ASSERT_TRUE(costmap_2d::makeFootprintFromString("[[1, 0], [0, 1], [-1, 0], [0, -1]]", points));
    std::vector<geometry_msgs::Point> oriented;
    costmap_2d::transformFootprint(2.0, 3.0, M_PI / 2, points, oriented);
    ASSERT_EQ(oriented.size(), 4U);
    EXPECT_NEAR(oriented[0].x, 2.0, 1e-12);
    EXPECT_NEAR(oriented[0].y, 4.0, 1e-12);
    EXPECT_NEAR(oriented[1].x, 1.0, 1e-12);
    EXPECT_NEAR(oriented[1].y, 3.0, 1e-12);
}

// ---- the costmap grid

TEST(Costmap, WorldAndCellsAgree)
{
    costmap_2d::Costmap2D grid(100, 80, 0.1, -2.0, -1.0, costmap_2d::FREE_SPACE);
    unsigned int mx, my;
    ASSERT_TRUE(grid.worldToMap(0.05, 0.05, mx, my));
    EXPECT_EQ(mx, 20U);
    EXPECT_EQ(my, 10U);
    double wx, wy;
    grid.mapToWorld(mx, my, wx, wy);
    EXPECT_NEAR(wx, 0.05, 1e-12);
    EXPECT_NEAR(wy, 0.05, 1e-12);
    EXPECT_FALSE(grid.worldToMap(-2.5, 0.0, mx, my));
    EXPECT_FALSE(grid.worldToMap(0.0, 7.1, mx, my));
}

TEST(Costmap, APolygonIsFilled)
{
    costmap_2d::Costmap2D grid(50, 50, 0.1, 0.0, 0.0, costmap_2d::FREE_SPACE);
    std::vector<geometry_msgs::Point> square(4);
    square[0].x = 1.0;  square[0].y = 1.0;
    square[1].x = 2.0;  square[1].y = 1.0;
    square[2].x = 2.0;  square[2].y = 2.0;
    square[3].x = 1.0;  square[3].y = 2.0;
    ASSERT_TRUE(grid.setConvexPolygonCost(square, costmap_2d::LETHAL_OBSTACLE));
    unsigned int mx, my;
    ASSERT_TRUE(grid.worldToMap(1.5, 1.5, mx, my));
    EXPECT_EQ(grid.getCost(mx, my), costmap_2d::LETHAL_OBSTACLE);
    ASSERT_TRUE(grid.worldToMap(2.5, 1.5, mx, my));
    EXPECT_EQ(grid.getCost(mx, my), costmap_2d::FREE_SPACE);
}

// ---- the costmap of a parameter file: the static layer and the inflation

class CostmapOfAFile : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        this->parameters = std::make_unique<move_base_test::ParameterFile>(MOVE_BASE_SHIPPED_CONFIG, "");
        this->configuration = std::make_unique<hypha::ConfigContext>(this->parameters->path());
        this->global = std::make_unique<costmap_2d::Costmap2DRos>("global_costmap");
        // the robot stands in the room at the start, the global frame is the map
        this->global->setTransformLookup(
            [](const std::string& target, const std::string& source, hypha::Time) -> std::optional<move_base::Transform> {
                if (target == "map" && source == "base_link") {
                    return move_base_test::planar(move_base_test::kStart);
                }
                return std::nullopt;
            });
        this->global->staticLayer()->setMap(move_base_test::room());
        this->global->updateMap(hypha::Time::fromNanos(1'000'000'000));
    }

    unsigned char costAt(double x, double y)
    {
        unsigned int mx, my;
        EXPECT_TRUE(this->global->getCostmap()->worldToMap(x, y, mx, my));
        return this->global->getCostmap()->getCost(mx, my);
    }

    std::unique_ptr<move_base_test::ParameterFile> parameters;
    std::unique_ptr<hypha::ConfigContext>          configuration;
    std::unique_ptr<costmap_2d::Costmap2DRos>      global;
};

TEST_F(CostmapOfAFile, TheStaticLayerSizesTheCostmapAndMarksTheWalls)
{
    EXPECT_EQ(this->global->getCostmap()->getSizeInCellsX(), 160U);
    EXPECT_EQ(this->global->getCostmap()->getSizeInCellsY(), 120U);
    EXPECT_NEAR(this->global->getCostmap()->getResolution(), 0.05, 1e-6);
    EXPECT_EQ(this->costAt(0.05, 3.0), costmap_2d::LETHAL_OBSTACLE);
    EXPECT_EQ(this->costAt(1.5, 2.0), costmap_2d::FREE_SPACE);
    EXPECT_TRUE(this->global->initialized());
}

TEST_F(CostmapOfAFile, TheInflationFallsOffWithTheDistanceFromTheWall)
{
    // inscribed radius of the 16-gon of 0.105 m plus the 0.01 m of padding: the cells nearer than it
    // are inscribed; beyond, the cost is 252 * exp(-10 * (distance - inscribed)), as upstream's
    const double inscribed = this->global->getLayeredCostmap()->getInscribedRadius();
    EXPECT_NEAR(inscribed, 0.113, 0.002);
    // the wall fills the cells of x 0 to 0.1; the inflation measures from the center of its last
    // cell, x = 0.075 m: the cell at 0.175 is 0.1 m from it, the one at 0.325 is 0.25 m
    EXPECT_EQ(this->costAt(0.175, 3.025), costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
    const double d = 0.25;
    const unsigned char expected = static_cast<unsigned char>((costmap_2d::INSCRIBED_INFLATED_OBSTACLE - 1) * std::exp(-10.0 * (d - inscribed)));
    EXPECT_NEAR(this->costAt(0.325, 3.025), expected, 2);
    // far from any wall: free
    EXPECT_EQ(this->costAt(1.5, 2.0), costmap_2d::FREE_SPACE);
    // the radius of the inflation (0.55 m) is the reach of it
    EXPECT_EQ(this->costAt(0.075 + 0.6, 3.025), costmap_2d::FREE_SPACE);
}

TEST_F(CostmapOfAFile, ARobotPoseOlderThanTheToleranceIsNoPose)
{
    // transform_tolerance is 0.5 s: a transform of TF that is 1 s old is refused, and one 0.2 s old is taken
    const hypha::Time now = hypha::Time::fromNanos(10'000'000'000);
    hypha::Time stamp = hypha::Time::fromNanos(9'000'000'000);
    this->global->setTransformLookup(
        [&stamp](const std::string& target, const std::string& source, hypha::Time) -> std::optional<costmap_2d::Costmap2DRos::TimedTransform> {
            if (target == "map" && source == "base_link") {
                return costmap_2d::Costmap2DRos::TimedTransform(move_base_test::planar(move_base_test::kStart), stamp);
            }
            return std::nullopt;
        });
    geometry_msgs::PoseStamped pose;
    EXPECT_FALSE(this->global->getRobotPose(pose, now));
    stamp = hypha::Time::fromNanos(9'800'000'000);
    EXPECT_TRUE(this->global->getRobotPose(pose, now));
    EXPECT_NEAR(pose.pose.position.x, move_base_test::kStart.x, 1e-9);
    // a transform that holds at every time (stamp 0) has no age
    stamp = hypha::Time{};
    EXPECT_TRUE(this->global->getRobotPose(pose, now));
}

// ---- navfn

TEST_F(CostmapOfAFile, NavfnPlansAroundTheWall)
{
    navfn::NavfnROS planner("NavfnROS", this->global.get());
    std::vector<geometry_msgs::PoseStamped> plan;
    ASSERT_TRUE(planner.makePlan(poseAt(1.5, 2.0), poseAt(6.0, 3.0), plan));
    ASSERT_GT(plan.size(), 60U);
    EXPECT_NEAR(plan.front().pose.position.x, 1.5, 0.1);
    EXPECT_NEAR(plan.back().pose.position.x, 6.0, 0.05);
    EXPECT_NEAR(plan.back().pose.position.y, 3.0, 0.05);
    // the plan goes through the gap, and stays out of the walls
    bool through_the_gap = false;
    double length = 0.0;
    for (size_t i = 0; i < plan.size(); ++i) {
        EXPECT_FALSE(move_base_test::occupied(move_base_test::room(), plan[i].pose.position.x, plan[i].pose.position.y)) << "pose " << i;
        if (std::fabs(plan[i].pose.position.x - 4.05) < 0.1 && plan[i].pose.position.y > 3.5) {
            through_the_gap = true;
        }
        if (i > 0) {
            length += std::hypot(plan[i].pose.position.x - plan[i - 1].pose.position.x, plan[i].pose.position.y - plan[i - 1].pose.position.y);
        }
    }
    EXPECT_TRUE(through_the_gap);
    // round the end of the wall (x 4, y 3.5): 5.2 m in a straight line from the start to the end of
    // the wall and on to the goal; the inflation keeps it a little further
    EXPECT_GT(length, 5.0);
    EXPECT_LT(length, 7.0);
}

TEST_F(CostmapOfAFile, NavfnFindsNoPathIntoTheClosedBox)
{
    navfn::NavfnROS planner("NavfnROS", this->global.get());
    std::vector<geometry_msgs::PoseStamped> plan;
    EXPECT_FALSE(planner.makePlan(poseAt(1.5, 2.0), poseAt(6.75, 1.05), plan));
    EXPECT_TRUE(plan.empty());
}

TEST_F(CostmapOfAFile, NavfnRefusesAGoalOffTheCostmapAndAFrameThatIsNotTheGlobalOne)
{
    navfn::NavfnROS planner("NavfnROS", this->global.get());
    std::vector<geometry_msgs::PoseStamped> plan;
    EXPECT_FALSE(planner.makePlan(poseAt(1.5, 2.0), poseAt(20.0, 3.0), plan));
    geometry_msgs::PoseStamped other = poseAt(6.0, 3.0);
    other.header.frame_id = "odom";
    EXPECT_FALSE(planner.makePlan(poseAt(1.5, 2.0), other, plan));
}

// ---- the rollout planner

class RolloutPlanner : public CostmapOfAFile
{
  protected:
    void SetUp() override
    {
        CostmapOfAFile::SetUp();
        this->planner = std::make_unique<base_local_planner::TrajectoryPlannerROS>("TrajectoryPlannerROS", this->global.get(), 20.0);
    }

    /// A straight plan along the x axis from the start, in the free part of the room.
    static std::vector<geometry_msgs::PoseStamped> straightPlan(double from, double to)
    {
        std::vector<geometry_msgs::PoseStamped> plan;
        for (double x = from; x <= to + 1e-9; x += 0.05) {
            plan.push_back(poseAt(x, 2.0));
        }
        return plan;
    }

    std::unique_ptr<base_local_planner::TrajectoryPlannerROS> planner;
    nav_msgs::Odometry                                         standing;
};

TEST_F(RolloutPlanner, DrivesAlongAPlanAtTheSpeedOfTheLimit)
{
    ASSERT_TRUE(this->planner->setPlan(straightPlan(1.5, 3.0)));
    geometry_msgs::Twist cmd;
    ASSERT_TRUE(this->planner->computeVelocityCommands(this->standing, hypha::Time::fromNanos(2'000'000'000), cmd));
    EXPECT_GT(cmd.linear.x, 0.04);  // min_vel_x
    EXPECT_LE(cmd.linear.x, 0.22 + 1e-9);
    EXPECT_NEAR(cmd.angular.z, 0.0, 0.7);
    EXPECT_FALSE(this->planner->isGoalReached());
    EXPECT_FALSE(this->planner->localPlan().empty());
    EXPECT_FALSE(this->planner->transformedPlan().empty());
}

TEST_F(RolloutPlanner, StopsAndTurnsToTheOrientationOfTheGoalWhereTheGoalIs)
{
    // the plan ends where the robot is, turned 90 degrees from it: rotate in place, then reached
    std::vector<geometry_msgs::PoseStamped> plan{poseAt(1.5, 2.0, M_PI / 2)};
    ASSERT_TRUE(this->planner->setPlan(plan));
    geometry_msgs::Twist cmd;
    ASSERT_TRUE(this->planner->computeVelocityCommands(this->standing, hypha::Time::fromNanos(2'000'000'000), cmd));
    EXPECT_EQ(cmd.linear.x, 0.0);
    EXPECT_GE(cmd.angular.z, 0.6 - 1e-9);  // min_in_place_vel_theta, to the left
    EXPECT_FALSE(this->planner->isGoalReached());

    // at the orientation: the goal is reached, and the command is zero
    plan = {poseAt(1.5, 2.0, 0.0)};
    ASSERT_TRUE(this->planner->setPlan(plan));
    ASSERT_TRUE(this->planner->computeVelocityCommands(this->standing, hypha::Time::fromNanos(2'000'000'000), cmd));
    EXPECT_TRUE(this->planner->isGoalReached());
    EXPECT_EQ(cmd.linear.x, 0.0);
    EXPECT_EQ(cmd.angular.z, 0.0);
}

TEST_F(RolloutPlanner, TakesAPlanInAnotherFrameToTheGlobalFrame)
{
    // the controller's frame is the map; the plan is in odom, which is where kOdomInMap says
    this->global->setTransformLookup(
        [](const std::string& target, const std::string& source, hypha::Time) -> std::optional<move_base::Transform> {
            if (target == "map" && source == "base_link") {
                return move_base_test::planar(move_base_test::kStart);
            }
            if (target == "map" && source == "odom") {
                return move_base_test::planar(move_base_test::kOdomInMap);
            }
            return std::nullopt;
        });
    const move_base::Transform odom_from_map = move_base_test::planar(move_base_test::kOdomInMap).inverse();
    std::vector<geometry_msgs::PoseStamped> plan;
    for (const auto& pose : straightPlan(1.5, 3.0)) {
        const move_base::Transform t = odom_from_map * move_base::Transform::fromMsg(pose.pose);
        geometry_msgs::PoseStamped in_odom = poseAt(t.origin().x, t.origin().y, t.yaw());
        in_odom.header.frame_id = "odom";
        plan.push_back(in_odom);
    }
    ASSERT_TRUE(this->planner->setPlan(plan));
    geometry_msgs::Twist cmd;
    ASSERT_TRUE(this->planner->computeVelocityCommands(this->standing, hypha::Time::fromNanos(2'000'000'000), cmd));
    EXPECT_GT(cmd.linear.x, 0.04);
    ASSERT_FALSE(this->planner->transformedPlan().empty());
    EXPECT_EQ(this->planner->transformedPlan().front().header.frame_id, "map");
    EXPECT_NEAR(this->planner->transformedPlan().front().pose.position.x, 1.5, 1e-6);
    EXPECT_NEAR(this->planner->transformedPlan().front().pose.position.y, 2.0, 1e-6);
}

TEST_F(RolloutPlanner, FailsWhereNoTransformOfThePlanIsKnownAndWhereThereIsNoPose)
{
    std::vector<geometry_msgs::PoseStamped> plan = straightPlan(1.5, 3.0);
    for (auto& pose : plan) {
        pose.header.frame_id = "odom";  // the lookup of this fixture knows no odom
    }
    ASSERT_TRUE(this->planner->setPlan(plan));
    geometry_msgs::Twist cmd;
    EXPECT_FALSE(this->planner->computeVelocityCommands(this->standing, hypha::Time::fromNanos(2'000'000'000), cmd));

    // a robot nowhere: no pose, no command
    this->global->setTransformLookup([](const std::string&, const std::string&, hypha::Time) { return std::nullopt; });
    ASSERT_TRUE(this->planner->setPlan(straightPlan(1.5, 3.0)));
    EXPECT_FALSE(this->planner->computeVelocityCommands(this->standing, hypha::Time::fromNanos(2'000'000'000), cmd));
}

}  // namespace
