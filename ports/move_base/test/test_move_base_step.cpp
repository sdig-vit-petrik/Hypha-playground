// The node's step without a bus: hypha::testing::StepHarness runs MoveBaseNode::step() in a world of
// its own (world.h): a room with a wall across it and a closed box, a laser whose scans are cast
// exactly, and a robot that obeys /cmd_vel. The loop is closed by the test: each tick delivers the
// transforms, the odometry and the scan of the robot where it is, steps the node, and moves the
// robot by the command the node sent. What upstream checked with a Stage world and a rostest is
// checked here without a bus, in simulated time. The parameter file is the shipped one, with the
// few keys a test changes.

#include <hypha/hypha.h>
#include <hypha/tf/testing.h>
#include <hypha/testing.h>
#include <request_reply/testing.h>
#include <sensor_msgs/point_cloud2_iterator.h>

#include "move_base/move_base_node.h"
#include "parameter_file.h"
#include "world.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace {

using move_base::MoveBaseNode;
using move_base_msgs::MoveBaseStatus;
using move_base_test::Pose;
using move_base_test::Robot;
using hypha::Time;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 100'000 * kMilli;  // 100 s
constexpr int64_t kTick = 50 * kMilli;        // controller_frequency 20 Hz
constexpr double kDt = 0.05;

hypha::CycleTime at(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

geometry_msgs::PoseStamped goalAt(const Pose& pose, const std::string& frame = "map")
{
    geometry_msgs::PoseStamped goal;
    goal.header.frame_id = frame;
    goal.pose.position.x = pose.x;
    goal.pose.position.y = pose.y;
    goal.pose.orientation = move_base::Transform::fromPlanar(0.0, 0.0, pose.yaw).toMsg().rotation;
    return goal;
}

double angleError(double a, double b)
{
    return std::atan2(std::sin(a - b), std::cos(a - b));
}

class MoveBaseStep : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        this->known = move_base_test::room();
        this->truth = move_base_test::room();
        this->build("");
    }

    void TearDown() override
    {
        this->clear();
    }

    void clear()
    {
        this->harness.reset();
        this->node.reset();
        this->configuration.reset();
        this->parameters.reset();
    }

    void build(const std::string& overrides)
    {
        this->clear();
        this->parameters = std::make_unique<move_base_test::ParameterFile>(MOVE_BASE_SHIPPED_CONFIG, overrides);
        this->configuration = std::make_unique<hypha::ConfigContext>(this->parameters->path());
        this->node = std::make_unique<MoveBaseNode>();
        this->harness = std::make_unique<hypha::testing::StepHarness>(*this->node);
        // the laser is on the base, once and for all: robot_state_publisher's job
        hypha::testing::deliverStatic(
            *this->harness, this->node->transforms,
            {move_base_test::stamped(
                move_base_test::planar(move_base_test::kMount), "base_link", "laser", hypha::toRosTime(Time::fromNanos(kStart)))});
        this->robot = Robot(move_base_test::kStart);
        this->now = kStart;
        this->ticks = 0;
        this->mapDelivered = false;
        this->statuses.clear();
        this->recoveries.clear();
        this->commands.clear();
    }

    /// One controller period: the world as the robot sees it goes in, the node steps, the robot obeys.
    void tick(bool withScan = true)
    {
        this->now += kTick;
        const hypha_msgs::RosTime stamp = hypha::toRosTime(Time::fromNanos(this->now));
        hypha::testing::deliver(*this->harness, this->node->transforms,
            {move_base_test::stamped(move_base_test::planar(move_base_test::kOdomInMap), "map", "odom", stamp),
             move_base_test::stamped(move_base_test::odomToBase(this->robot.pose), "odom", "base_link", stamp)});
        if (this->odometryRuns) {
            this->harness->deliver(this->node->odom, this->robot.odometry(stamp), Time::fromNanos(this->now));
        }
        if (withScan && this->ticks % 2 == 0) {  // a 10 Hz laser
            this->harness->deliver(
                *this->node->laserPort("scan"), {move_base_test::scanFrom(this->truth, this->robot.pose, stamp)}, Time::fromNanos(this->now));
        }
        if (!this->mapDelivered) {
            this->harness->deliver(this->node->map, {this->known}, Time::fromNanos(this->now));
            this->mapDelivered = true;
        }
        if (this->pendingGoal) {
            this->harness->deliver(this->node->goal, {*this->pendingGoal}, Time::fromNanos(this->now));
            this->pendingGoal.reset();
        }
        if (this->pendingCancel) {
            this->harness->deliver(this->node->cancel, {std_msgs::Empty{}}, Time::fromNanos(this->now));
            this->pendingCancel = false;
        }
        this->harness->step(*this->node, at(this->now));
        ++this->ticks;
        this->collect();
        this->robot.advance(this->lastCommand, kDt);
    }

    void collect()
    {
        this->stepStatuses = this->harness->sent(this->node->status);
        for (const auto& status : this->stepStatuses) {
            this->statuses.push_back(status);
        }
        for (const auto& status : this->harness->sent(this->node->recovery_status)) {
            this->recoveries.push_back(status);
        }
        for (const auto& cmd : this->harness->sent(this->node->cmd_vel)) {
            this->lastCommand = cmd;
            this->commands.push_back(cmd);
        }
    }

    void run(int count)
    {
        for (int i = 0; i < count; ++i) {
            this->tick();
        }
    }

    /// Ticks until a goal of the node ends (a status that is not ACTIVE) or @p limit ticks pass.
    bool runToEnd(int limit)
    {
        for (int i = 0; i < limit; ++i) {
            this->tick();
            for (const auto& status : this->stepStatuses) {
                if (status.state != MoveBaseStatus::ACTIVE) {
                    return true;
                }
            }
        }
        return false;
    }

    /// The tick that gets the node going: the map in, the costmaps updated.
    void warmUp()
    {
        this->run(10);
    }

    /// Whether the robot, a disk of 0.105 m, is clear of the walls of the world.
    bool robotIsFree() const
    {
        for (int k = 0; k < 16; ++k) {
            const double a = k * M_PI / 8.0;
            if (move_base_test::occupied(this->truth, this->robot.pose.x + 0.105 * std::cos(a), this->robot.pose.y + 0.105 * std::sin(a))) {
                return false;
            }
        }
        return true;
    }

    /// The local costmap around the robot, one character a cell (. free, + inflated, # inscribed, X lethal), for a failure
    std::string dumpLocalCostmap(int radius = 16) const
    {
        costmap_2d::Costmap2D* local = this->node->controllerCostmap().getCostmap();
        const move_base::Transform in_odom = move_base_test::odomToBase(this->robot.pose);
        unsigned int cx = 0, cy = 0;
        local->worldToMap(in_odom.origin().x, in_odom.origin().y, cx, cy);
        std::string out = "robot at " + std::to_string(this->robot.pose.x) + ", " + std::to_string(this->robot.pose.y) + ", yaw " +
                          std::to_string(this->robot.pose.yaw) + "\n";
        for (int dy = radius; dy >= -radius; --dy) {
            for (int dx = -radius; dx <= radius; ++dx) {
                const int x = static_cast<int>(cx) + dx, y = static_cast<int>(cy) + dy;
                if (x < 0 || y < 0 || x >= static_cast<int>(local->getSizeInCellsX()) || y >= static_cast<int>(local->getSizeInCellsY())) {
                    out += ' ';
                } else if (dx == 0 && dy == 0) {
                    out += 'R';
                } else {
                    const unsigned char c = local->getCost(x, y);
                    out += c == costmap_2d::LETHAL_OBSTACLE ? 'X' : c == costmap_2d::INSCRIBED_INFLATED_OBSTACLE ? '#' : c > 0 ? '+' : '.';
                }
            }
            out += '\n';
        }
        return out;
    }

    const MoveBaseStatus& lastStatus() const
    {
        return this->statuses.back();
    }

    nav_msgs::OccupancyGrid                           known;
    nav_msgs::OccupancyGrid                           truth;
    std::unique_ptr<move_base_test::ParameterFile>    parameters;
    std::unique_ptr<hypha::ConfigContext>             configuration;
    std::unique_ptr<MoveBaseNode>                     node;
    std::unique_ptr<hypha::testing::StepHarness>      harness;
    Robot                                             robot{move_base_test::kStart};
    int64_t                                           now{kStart};
    int                                               ticks{0};
    bool                                              mapDelivered{false};
    bool                                              odometryRuns{true};
    std::optional<geometry_msgs::PoseStamped>         pendingGoal;
    bool                                              pendingCancel{false};
    geometry_msgs::Twist                              lastCommand;
    std::vector<geometry_msgs::Twist>                 commands;
    std::vector<MoveBaseStatus>                       statuses;
    std::vector<MoveBaseStatus>                       stepStatuses;
    std::vector<move_base_msgs::RecoveryStatus>       recoveries;
};

TEST_F(MoveBaseStep, IdleSendsNothing)
{
    this->run(20);
    EXPECT_FALSE(this->node->goalActive());
    EXPECT_TRUE(this->statuses.empty());
    EXPECT_TRUE(this->commands.empty());
    // the global costmap has the map: a wall is lethal, a free cell is not, the room is inflated near the wall
    costmap_2d::Costmap2D* global = this->node->plannerCostmap().getCostmap();
    unsigned int mx, my;
    ASSERT_TRUE(global->worldToMap(0.05, 3.0, mx, my));
    EXPECT_EQ(global->getCost(mx, my), costmap_2d::LETHAL_OBSTACLE);
    ASSERT_TRUE(global->worldToMap(1.5, 2.0, mx, my));
    EXPECT_EQ(global->getCost(mx, my), costmap_2d::FREE_SPACE);
    ASSERT_TRUE(global->worldToMap(0.25, 3.0, mx, my));
    EXPECT_GT(global->getCost(mx, my), costmap_2d::FREE_SPACE);
    EXPECT_LT(global->getCost(mx, my), costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
}

TEST_F(MoveBaseStep, DrivesToTheGoalAroundTheWall)
{
    this->warmUp();
    this->pendingGoal = goalAt(move_base_test::kGoal);
    bool crossedByTheGap = false;
    bool collided = false;
    double fastest = 0.0;
    double fastestTurn = 0.0;
    bool ended = false;
    for (int i = 0; i < 2400 && !ended; ++i) {
        this->tick();
        collided = collided || !this->robotIsFree();
        fastest = std::max(fastest, std::fabs(this->robot.twist.linear.x));
        fastestTurn = std::max(fastestTurn, std::fabs(this->robot.twist.angular.z));
        if (std::fabs(this->robot.pose.x - 4.05) < 0.1 && this->robot.pose.y > 3.5) {
            crossedByTheGap = true;
        }
        for (const auto& status : this->stepStatuses) {
            ended = ended || status.state != MoveBaseStatus::ACTIVE;
        }
    }
    ASSERT_TRUE(ended) << "the goal did not end\n" << this->dumpLocalCostmap();
    EXPECT_EQ(this->lastStatus().state, MoveBaseStatus::SUCCEEDED);
    EXPECT_EQ(this->lastStatus().text, "Goal reached.");
    EXPECT_FALSE(this->node->goalActive());
    EXPECT_FALSE(collided);
    EXPECT_TRUE(crossedByTheGap) << "the plan has to lead through the gap of the wall";
    EXPECT_NEAR(this->robot.pose.x, move_base_test::kGoal.x, 0.15);
    EXPECT_NEAR(this->robot.pose.y, move_base_test::kGoal.y, 0.15);
    EXPECT_LT(std::fabs(angleError(this->robot.pose.yaw, move_base_test::kGoal.yaw)), 0.15);
    // the commands stay inside the limits of the planner, and the robot stands still at the end
    EXPECT_LE(fastest, 0.22 + 1e-6);
    EXPECT_LE(fastestTurn, 2.0 + 1e-6);
    EXPECT_EQ(this->commands.back().linear.x, 0.0);
    EXPECT_EQ(this->commands.back().angular.z, 0.0);
    // a path of some 7 m around the wall, not a detour of tens
    EXPECT_GT(this->robot.travelled, 5.0);
    EXPECT_LT(this->robot.travelled, 11.0);
}

TEST_F(MoveBaseStep, PublishesTheGoalThePlanAndTheFeedback)
{
    this->warmUp();
    this->pendingGoal = goalAt(move_base_test::kGoal);
    this->tick();
    // the goal is echoed, latched, in the global frame
    const auto& goals = this->harness->sent(this->node->current_goal);
    ASSERT_EQ(goals.size(), 1U);
    EXPECT_EQ(goals[0].header.frame_id, "map");
    EXPECT_NEAR(goals[0].pose.position.x, move_base_test::kGoal.x, 1e-9);
    // the state of the goal: active, with the goal and the pose of the robot. The plan is made in this
    // step, so the controller takes it in the next
    ASSERT_EQ(this->stepStatuses.size(), 1U);
    EXPECT_EQ(this->stepStatuses[0].state, MoveBaseStatus::ACTIVE);
    EXPECT_EQ(this->stepStatuses[0].phase, MoveBaseStatus::CONTROLLING);
    EXPECT_NEAR(this->stepStatuses[0].goal.pose.position.y, move_base_test::kGoal.y, 1e-9);
    EXPECT_NEAR(this->stepStatuses[0].base_position.pose.position.x, move_base_test::kStart.x, 0.01);
    // the plan is made in that step, from the robot to the goal
    const auto& plans = this->harness->sent(this->node->plan);
    ASSERT_EQ(plans.size(), 1U);
    ASSERT_GT(plans[0].poses.size(), 50U);
    EXPECT_EQ(plans[0].header.frame_id, "map");
    EXPECT_NEAR(plans[0].poses.front().pose.position.x, move_base_test::kStart.x, 0.1);
    EXPECT_NEAR(plans[0].poses.back().pose.position.x, move_base_test::kGoal.x, 0.1);
    EXPECT_NEAR(plans[0].poses.back().pose.position.y, move_base_test::kGoal.y, 0.1);
    // and the next step drives: controlling, a command, and the plans of the controller
    this->tick();
    EXPECT_EQ(this->stepStatuses.at(0).phase, MoveBaseStatus::CONTROLLING);
    ASSERT_EQ(this->harness->sent(this->node->cmd_vel).size(), 1U);
    EXPECT_GT(this->harness->sent(this->node->cmd_vel)[0].linear.x, 0.0);
    EXPECT_EQ(this->harness->sent(this->node->global_plan).size(), 1U);
    EXPECT_EQ(this->harness->sent(this->node->local_plan).size(), 1U);
    EXPECT_GT(this->harness->sent(this->node->local_plan)[0].poses.size(), 5U);
}

TEST_F(MoveBaseStep, CancelStopsTheRobot)
{
    this->warmUp();
    this->pendingGoal = goalAt(move_base_test::kGoal);
    this->run(40);
    ASSERT_TRUE(this->node->goalActive());
    ASSERT_GT(this->robot.twist.linear.x, 0.0);

    this->pendingCancel = true;
    this->tick();
    EXPECT_FALSE(this->node->goalActive());
    ASSERT_EQ(this->stepStatuses.size(), 1U);
    EXPECT_EQ(this->stepStatuses[0].state, MoveBaseStatus::PREEMPTED);
    EXPECT_EQ(this->stepStatuses[0].text, "Cancelled");
    ASSERT_EQ(this->harness->sent(this->node->cmd_vel).size(), 1U);
    EXPECT_EQ(this->harness->sent(this->node->cmd_vel)[0].linear.x, 0.0);
    EXPECT_EQ(this->harness->sent(this->node->cmd_vel)[0].angular.z, 0.0);
    // and then it is quiet
    this->tick();
    EXPECT_TRUE(this->harness->sent(this->node->cmd_vel).empty());
    EXPECT_TRUE(this->harness->sent(this->node->status).empty());
    // a cancel with no goal is no error
    this->pendingCancel = true;
    this->tick();
    EXPECT_TRUE(this->harness->sent(this->node->status).empty());
}

TEST_F(MoveBaseStep, ANewGoalPreemptsTheOldOne)
{
    this->warmUp();
    this->pendingGoal = goalAt(move_base_test::kGoal);
    this->run(20);
    const Pose other{1.5, 4.5, 3.0};
    this->pendingGoal = goalAt(other);
    this->tick();
    ASSERT_EQ(this->stepStatuses.size(), 2U);
    EXPECT_EQ(this->stepStatuses[0].state, MoveBaseStatus::PREEMPTED);
    EXPECT_NEAR(this->stepStatuses[0].goal.pose.position.x, move_base_test::kGoal.x, 1e-9);
    EXPECT_EQ(this->stepStatuses[1].state, MoveBaseStatus::ACTIVE);
    EXPECT_NEAR(this->stepStatuses[1].goal.pose.position.x, other.x, 1e-9);
    EXPECT_TRUE(this->node->goalActive());
    // and the robot goes to the new goal
    ASSERT_TRUE(this->runToEnd(1500));
    EXPECT_EQ(this->lastStatus().state, MoveBaseStatus::SUCCEEDED);
    EXPECT_NEAR(this->robot.pose.x, other.x, 0.15);
    EXPECT_NEAR(this->robot.pose.y, other.y, 0.15);
}

TEST_F(MoveBaseStep, AGoalWithAnInvalidQuaternionIsAborted)
{
    this->warmUp();
    geometry_msgs::PoseStamped tilted = goalAt(move_base_test::kGoal);
    tilted.pose.orientation.x = 0.5;  // not about the vertical
    tilted.pose.orientation.z = 0.0;
    tilted.pose.orientation.w = 0.5;
    geometry_msgs::PoseStamped zero = goalAt(move_base_test::kGoal);
    zero.pose.orientation = {};
    geometry_msgs::PoseStamped nan = goalAt(move_base_test::kGoal);
    nan.pose.orientation.w = std::nan("");
    for (const auto& goal : {tilted, zero, nan}) {
        this->pendingGoal = goal;
        this->tick();
        ASSERT_EQ(this->stepStatuses.size(), 1U);
        EXPECT_EQ(this->stepStatuses[0].state, MoveBaseStatus::ABORTED);
        EXPECT_EQ(this->stepStatuses[0].text, "Aborting on goal because it was sent with an invalid quaternion");
        EXPECT_FALSE(this->node->goalActive());
        EXPECT_TRUE(this->harness->sent(this->node->plan).empty());
    }
}

TEST_F(MoveBaseStep, AGoalInAnotherFrameIsTakenToTheGlobalFrame)
{
    this->warmUp();
    // the goal of the room's far side, said in the odom frame
    const move_base::Transform in_odom = move_base_test::planar(move_base_test::kOdomInMap).inverse() * move_base_test::planar(move_base_test::kGoal);
    Pose pose{in_odom.origin().x, in_odom.origin().y, in_odom.yaw()};
    this->pendingGoal = goalAt(pose, "odom");
    this->tick();
    const auto& goals = this->harness->sent(this->node->current_goal);
    ASSERT_EQ(goals.size(), 1U);
    EXPECT_EQ(goals[0].header.frame_id, "map");
    EXPECT_NEAR(goals[0].pose.position.x, move_base_test::kGoal.x, 1e-6);
    EXPECT_NEAR(goals[0].pose.position.y, move_base_test::kGoal.y, 1e-6);
    EXPECT_NEAR(angleError(move_base::Transform::fromMsg(goals[0].pose).yaw(), move_base_test::kGoal.yaw), 0.0, 1e-6);
}

TEST_F(MoveBaseStep, AGoalNoPathLeadsToIsAbortedAfterTheRecoveryBehaviors)
{
    this->build("planner_patience = 0.5\n");
    this->warmUp();
    this->pendingGoal = goalAt(move_base_test::kBoxGoal);
    ASSERT_TRUE(this->runToEnd(1500));
    EXPECT_EQ(this->lastStatus().state, MoveBaseStatus::ABORTED);
    EXPECT_EQ(this->lastStatus().text, "Failed to find a valid plan. Even after executing recovery behaviors.");
    EXPECT_FALSE(this->node->goalActive());
    // upstream's list, in order: clear, rotate, clear further, rotate
    ASSERT_EQ(this->recoveries.size(), 4U);
    const std::vector<std::string> names{"conservative_reset", "rotate_recovery", "aggressive_reset", "rotate_recovery"};
    for (size_t i = 0; i < 4; ++i) {
        EXPECT_EQ(this->recoveries[i].recovery_behavior_name, names[i]);
        EXPECT_EQ(this->recoveries[i].current_recovery_number, i);
        EXPECT_EQ(this->recoveries[i].total_number_of_recoveries, 4U);
    }
    // each rotation is a turn all the way round, about the spot
    EXPECT_NEAR(std::fabs(this->robot.turned), 2 * 2 * M_PI, 1.0);
    EXPECT_NEAR(this->robot.pose.x, move_base_test::kStart.x, 0.05);
    EXPECT_NEAR(this->robot.pose.y, move_base_test::kStart.y, 0.05);
    EXPECT_EQ(this->commands.back().angular.z, 0.0);
}

TEST_F(MoveBaseStep, RecoveryBehaviorsCanBeLeftOut)
{
    this->build("planner_patience = 0.5\nrecovery_behavior_enabled = false\n");
    this->warmUp();
    this->pendingGoal = goalAt(move_base_test::kBoxGoal);
    ASSERT_TRUE(this->runToEnd(200));
    EXPECT_EQ(this->lastStatus().state, MoveBaseStatus::ABORTED);
    EXPECT_TRUE(this->recoveries.empty());
    EXPECT_NEAR(this->robot.turned, 0.0, 1e-9);
}

TEST_F(MoveBaseStep, AScanThatStopsStopsTheRobot)
{
    this->warmUp();
    this->pendingGoal = goalAt(move_base_test::kGoal);
    this->run(80);
    ASSERT_TRUE(this->node->goalActive());
    ASSERT_GT(std::fabs(this->robot.twist.linear.x), 0.05);

    // the laser is silent: after its expected_update_rate (0.5 s) the costmap is not current, and the
    // node does not command a robot that cannot see
    for (int i = 0; i < 20; ++i) {
        this->tick(false);
    }
    EXPECT_TRUE(this->node->goalActive());
    EXPECT_EQ(this->robot.twist.linear.x, 0.0);
    EXPECT_EQ(this->robot.twist.angular.z, 0.0);
    const double stopped_at = this->robot.travelled;
    for (int i = 0; i < 3; ++i) {
        this->tick(false);
    }
    EXPECT_EQ(this->robot.travelled, stopped_at);

    // and it goes on when the laser does
    this->run(60);
    EXPECT_GT(this->robot.travelled, stopped_at + 0.1);
}

TEST_F(MoveBaseStep, AnOdometryThatStopsDegradesTheNodeWhichDrivesOn)
{
    this->warmUp();
    this->pendingGoal = goalAt(move_base_test::kGoal);
    this->run(60);
    ASSERT_TRUE(this->node->goalActive());
    ASSERT_EQ(this->harness->state().level(), hypha::State::Level::Ready);

    // past the silence_ms of 1000 of the shipped file: the planner keeps the velocity it last knew
    this->odometryRuns = false;
    this->run(22);
    EXPECT_EQ(this->harness->state().level(), hypha::State::Level::Degraded);
    EXPECT_EQ(this->harness->state().reason(), "the odometry is stale");
    EXPECT_TRUE(this->node->goalActive());
    const double travelled = this->robot.travelled;
    this->run(3);
    EXPECT_GT(this->robot.travelled, travelled);

    this->odometryRuns = true;
    this->tick();
    EXPECT_EQ(this->harness->state().level(), hypha::State::Level::Ready);
}

TEST_F(MoveBaseStep, MarksWhatTheLaserSeesInTheLocalCostmapOnly)
{
    // a crate the map does not have, 1.5 m ahead of the robot
    move_base_test::fill(this->truth, 3.0, 1.9, 3.2, 2.2);
    this->run(12);
    costmap_2d::Costmap2D* local = this->node->controllerCostmap().getCostmap();
    // the local costmap is in the odom frame
    const move_base::Transform in_odom = move_base_test::planar(move_base_test::kOdomInMap).inverse() * move_base::Transform::fromPlanar(3.0, 2.05, 0.0);
    unsigned int mx, my;
    ASSERT_TRUE(local->worldToMap(in_odom.origin().x, in_odom.origin().y, mx, my));
    EXPECT_EQ(local->getCost(mx, my), costmap_2d::LETHAL_OBSTACLE);
    // the global costmap never sees it: it is the map's
    costmap_2d::Costmap2D* global = this->node->plannerCostmap().getCostmap();
    ASSERT_TRUE(global->worldToMap(3.0, 2.05, mx, my));
    EXPECT_EQ(global->getCost(mx, my), costmap_2d::FREE_SPACE);
}

TEST_F(MoveBaseStep, AnObservationSourceOfPointCloudsHasAnInputOfItsOwn)
{
    this->build(
        "[local_costmap.obstacles]\nobservation_sources = [\"scan\", \"cloud\"]\n"
        "[local_costmap.obstacles.cloud]\ndata_type = \"PointCloud2\"\nsensor_frame = \"laser\"\nmarking = true\n"
        "clearing = false\nobstacle_range = 3.0\nmin_obstacle_height = -1.0\nmax_obstacle_height = 2.0\n"
        "[ports.inputs.cloud]\ntopic = \"/cloud\"\n");
    ASSERT_NE(this->node->cloudPort("cloud"), nullptr);
    EXPECT_EQ(this->node->laserPort("cloud"), nullptr);
    ASSERT_NE(this->node->laserPort("scan"), nullptr);

    // one point, 1 m ahead of the laser, in the laser's frame
    sensor_msgs::PointCloud2 cloud;
    cloud.header.frame_id = "laser";
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(1);
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    *x = 1.0F;
    *y = 0.0F;
    *z = 0.3F;
    this->run(4);
    const hypha_msgs::RosTime stamp = hypha::toRosTime(Time::fromNanos(this->now + kTick));
    cloud.header.stamp = stamp;
    this->harness->deliver(*this->node->cloudPort("cloud"), {cloud}, Time::fromNanos(this->now + kTick));
    this->tick();

    const move_base::Transform laser = move_base_test::planar(move_base_test::kStart) * move_base_test::planar(move_base_test::kMount);
    const move_base::Transform in_odom =
        move_base_test::planar(move_base_test::kOdomInMap).inverse() * laser * move_base::Transform::fromPlanar(1.0, 0.0, 0.0);
    unsigned int mx, my;
    costmap_2d::Costmap2D* local = this->node->controllerCostmap().getCostmap();
    ASSERT_TRUE(local->worldToMap(in_odom.origin().x, in_odom.origin().y, mx, my));
    // the update of the costmap that has the cloud is due within the next 0.1 s
    this->tick(false);
    this->tick(false);
    EXPECT_EQ(local->getCost(mx, my), costmap_2d::LETHAL_OBSTACLE);
}

TEST_F(MoveBaseStep, AVoxelLayerMarksWhatTheLaserSeesAndFiltersACloudByHeight)
{
    this->build(
        "[local_costmap.obstacles]\ntype = \"voxel\"\npublish_voxel_map = true\nz_voxels = 10\nz_resolution = 0.2\n"
        "observation_sources = [\"scan\", \"cloud\"]\n"
        "[local_costmap.obstacles.cloud]\ndata_type = \"PointCloud2\"\nsensor_frame = \"laser\"\nmarking = true\n"
        "clearing = false\nobstacle_range = 3.0\nmin_obstacle_height = -1.0\nmax_obstacle_height = 5.0\n"
        "[ports.inputs.cloud]\ntopic = \"/cloud\"\n"
        "[ports.outputs.local_voxel_grid]\ntopic = \"/voxels\"\n");
    ASSERT_NE(this->node->controllerCostmap().voxelLayer(), nullptr);
    move_base_test::fill(this->truth, 3.0, 1.9, 3.2, 2.2);
    // two points of a cloud, 1 m and 1.5 m ahead of the laser: one at 1.0 m high, one at 2.5 m, above the layer's max_obstacle_height (2.0)
    sensor_msgs::PointCloud2 cloud;
    cloud.header.frame_id = "laser";
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(2);
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    *x = 1.0F; *y = 0.5F; *z = 1.0F;
    ++x; ++y; ++z;
    *x = 1.0F; *y = -0.5F; *z = 2.5F;
    this->run(4);
    cloud.header.stamp = hypha::toRosTime(Time::fromNanos(this->now + kTick));
    this->harness->deliver(*this->node->cloudPort("cloud"), {cloud}, Time::fromNanos(this->now + kTick));
    this->tick();
    this->tick(false);
    this->tick(false);

    costmap_2d::Costmap2D* local = this->node->controllerCostmap().getCostmap();
    const move_base::Transform laser = move_base_test::planar(move_base_test::kStart) * move_base_test::planar(move_base_test::kMount);
    const auto cell = [&](double lx, double ly) {
        const move_base::Transform in_odom =
            move_base_test::planar(move_base_test::kOdomInMap).inverse() * laser * move_base::Transform::fromPlanar(lx, ly, 0.0);
        unsigned int mx = 0, my = 0;
        EXPECT_TRUE(local->worldToMap(in_odom.origin().x, in_odom.origin().y, mx, my));
        return local->getCost(mx, my);
    };
    EXPECT_EQ(cell(1.0, 0.5), costmap_2d::LETHAL_OBSTACLE);   // the point of 1.0 m
    EXPECT_LT(cell(1.0, -0.5), costmap_2d::INSCRIBED_INFLATED_OBSTACLE);  // the point above the limit
    // the laser's crate is marked too, as by the plain layer
    const move_base::Transform crate = move_base_test::planar(move_base_test::kOdomInMap).inverse() * move_base::Transform::fromPlanar(3.0, 2.05, 0.0);
    unsigned int mx, my;
    ASSERT_TRUE(local->worldToMap(crate.origin().x, crate.origin().y, mx, my));
    EXPECT_EQ(local->getCost(mx, my), costmap_2d::LETHAL_OBSTACLE);
    // and the voxel grid is on its topic, with the sizes of the layer
    const auto& grids = this->harness->sent(this->node->local_voxel_grid);
    ASSERT_FALSE(grids.empty());
    EXPECT_EQ(grids.back().size_z, 10U);
    EXPECT_EQ(grids.back().size_x, local->getSizeInCellsX());
    EXPECT_NEAR(grids.back().resolutions.z, 0.2, 1e-9);
    EXPECT_EQ(grids.back().data.size(), static_cast<size_t>(local->getSizeInCellsX()) * local->getSizeInCellsY());
}

TEST_F(MoveBaseStep, AnObservationSourceOfAnotherDataTypeIsRefusedAtTheStart)
{
    EXPECT_THROW(this->build("[local_costmap.obstacles.scan]\ndata_type = \"PointCloud\"\n"), hypha::ConfigError);
}

TEST_F(MoveBaseStep, ClearCostmapsResetsTheLayers)
{
    this->run(12);
    // a cell far from the robot, which the costmap's updates (a window around it) do not touch
    costmap_2d::Costmap2D* global = this->node->plannerCostmap().getCostmap();
    unsigned int mx, my;
    ASSERT_TRUE(global->worldToMap(6.5, 5.0, mx, my));
    global->setCost(mx, my, costmap_2d::LETHAL_OBSTACLE);
    this->run(10);
    EXPECT_EQ(global->getCost(mx, my), costmap_2d::LETHAL_OBSTACLE);

    auto request = request_reply::testing::request(*this->harness, this->node->clear_costmaps, std_srvs::Empty::Request{});
    this->tick();
    EXPECT_TRUE(request.replied());
    EXPECT_EQ(global->getCost(mx, my), costmap_2d::FREE_SPACE);
    // and the map is still there: the static layer gives it back
    this->run(10);
    ASSERT_TRUE(global->worldToMap(0.05, 3.0, mx, my));
    EXPECT_EQ(global->getCost(mx, my), costmap_2d::LETHAL_OBSTACLE);
}

TEST_F(MoveBaseStep, MakesAPlanOnRequestWhenIdle)
{
    this->warmUp();
    nav_msgs::GetPlan::Request ask;
    ask.goal = goalAt(move_base_test::kGoal);
    auto request = request_reply::testing::request(*this->harness, this->node->make_plan, ask);
    this->tick();
    ASSERT_TRUE(request.replied()) << request.describe();
    const nav_msgs::GetPlan::Response response = request.response();
    ASSERT_GT(response.plan.poses.size(), 50U);
    EXPECT_EQ(response.plan.header.frame_id, "map");
    EXPECT_NEAR(response.plan.poses.front().pose.position.x, move_base_test::kStart.x, 0.1);
    EXPECT_NEAR(response.plan.poses.back().pose.position.x, move_base_test::kGoal.x, 0.1);
    // no goal was started by it
    EXPECT_FALSE(this->node->goalActive());
    EXPECT_TRUE(this->harness->sent(this->node->status).empty());

    // a goal that is in a wall: the plan of the nearest goal within the tolerance, and the goal added
    nav_msgs::GetPlan::Request wall;
    wall.goal = goalAt({4.05, 1.0, 0.0});
    wall.tolerance = 0.5;
    auto tolerant = request_reply::testing::request(*this->harness, this->node->make_plan, wall);
    this->tick();
    ASSERT_TRUE(tolerant.replied()) << tolerant.describe();
    ASSERT_FALSE(tolerant.response().plan.poses.empty());
    EXPECT_NEAR(tolerant.response().plan.poses.back().pose.position.x, 4.05, 1e-9);
}

TEST_F(MoveBaseStep, RefusesToMakeAPlanWhileAGoalIsActive)
{
    this->warmUp();
    this->pendingGoal = goalAt(move_base_test::kGoal);
    this->run(5);
    nav_msgs::GetPlan::Request ask;
    ask.goal = goalAt(move_base_test::kGoal);
    auto request = request_reply::testing::request(*this->harness, this->node->make_plan, ask);
    this->tick();
    EXPECT_TRUE(request.refused()) << request.describe();
}

TEST_F(MoveBaseStep, ARecoveryBehaviorOfAnotherTypeIsRefusedAtTheStart)
{
    EXPECT_THROW(this->build("recovery_behaviors = [\"mine\"]\n[mine]\ntype = \"stuck_recovery\"\n"), hypha::ConfigError);
}

TEST_F(MoveBaseStep, ALayerOfAnotherTypeIsRefusedAtTheStart)
{
    EXPECT_THROW(this->build("[local_costmap.inflation]\ntype = \"sonar\"\n"), hypha::ConfigError);
}

TEST_F(MoveBaseStep, APlannerOfAnotherPluginIsRefusedAtTheStart)
{
    EXPECT_THROW(this->build("base_local_planner = \"dwa_local_planner/DWAPlannerROS\"\n"), hypha::ConfigError);
    EXPECT_THROW(this->build("base_global_planner = \"global_planner/GlobalPlanner\"\n"), hypha::ConfigError);
}

TEST_F(MoveBaseStep, AValueOutOfRangeIsRefusedAtTheStart)
{
    EXPECT_THROW(this->build("controller_frequency = 0.0\n"), hypha::ConfigError);
    EXPECT_THROW(this->build("[TrajectoryPlannerROS]\nvx_samples = 0\n"), hypha::ConfigError);
}

}  // namespace
