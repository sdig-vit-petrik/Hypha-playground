// move_base on the bus: what upstream's rostests did with Stage, with a world of this test's own. The
// node runs in this process on host time, with the shipped parameter file. The test is the rest of
// the system: it publishes the map, the scans, the odometry, and the transforms on /tf and /tf_static,
// sends the goal on /move_base_simple/goal, drives its robot with what comes on /cmd_vel, and reads
// /move_base/status and the plan. The loop is closed over the bus, in real time at 20 Hz.

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>
#include <hypha/tf/broadcaster.h>
#include <hypha/tf/transform_buffer.h>

#include "move_base/move_base_node.h"
#include "parameter_file.h"
#include "world.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <vector>

namespace {

using namespace hypha::literals;
using move_base::MoveBaseNode;
using move_base_msgs::MoveBaseStatus;
using move_base_test::Pose;

template <typename M>
struct Collect
{
    std::vector<M>* received;

    void operator()(const typename hypha::testing::Subscriber<M>::ConstPtr& message) const
    {
        this->received->push_back(*message);
    }
};

class MoveBaseBus : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        this->known = move_base_test::room();
        // the shipped file, with a start that does not wait for a scan that is late
        this->parameters = std::make_unique<move_base_test::ParameterFile>(MOVE_BASE_SHIPPED_CONFIG, "");
        this->node.emplace("move_base_bus", this->parameters->path());
        this->tfPublisher.emplace(*this->node);
        this->staticPublisher.emplace(*this->node);
        this->mapPublisher.emplace(this->node->advertise<nav_msgs::OccupancyGrid>(hypha::Topic{"/map"}));
        this->scanPublisher.emplace(this->node->advertise<sensor_msgs::LaserScan>(hypha::Topic{"/scan"}));
        this->odomPublisher.emplace(this->node->advertise<nav_msgs::Odometry>(hypha::Topic{"/odom"}));
        this->goalPublisher.emplace(this->node->advertise<geometry_msgs::PoseStamped>(hypha::Topic{"/move_base_simple/goal"}));
        this->cancelPublisher.emplace(this->node->advertise<std_msgs::Empty>(hypha::Topic{"/move_base/cancel"}));
        this->cmdSubscriber.emplace(this->node->subscribe<geometry_msgs::Twist>(
            hypha::Topic{"/cmd_vel"}, [this](const hypha::testing::Subscriber<geometry_msgs::Twist>::ConstPtr& message) {
                this->command = *message;
                ++this->commands;
            }));
        this->statusSubscriber.emplace(this->node->subscribe<MoveBaseStatus>(
            hypha::Topic{"/move_base/status"}, Collect<MoveBaseStatus>{&this->statuses}));
        this->planSubscriber.emplace(this->node->subscribe<nav_msgs::Path>(
            hypha::Topic{"/move_base/NavfnROS/plan"}, Collect<nav_msgs::Path>{&this->plans}));  // the policy of the port: a large message

        // the laser is on the base, once and for all
        ASSERT_TRUE(this->staticPublisher->send(move_base_test::stamped(
            move_base_test::planar(move_base_test::kMount), "base_link", "laser", hypha::toRosTime(hypha::now()))));

        this->moveBase = std::make_unique<MoveBaseNode>();
        const auto started = this->moveBase->start();
        ASSERT_TRUE(started.has_value()) << started.error();
    }

    void TearDown() override
    {
        this->planSubscriber.reset();
        this->statusSubscriber.reset();
        this->cmdSubscriber.reset();
        this->cancelPublisher.reset();
        this->goalPublisher.reset();
        this->odomPublisher.reset();
        this->scanPublisher.reset();
        this->mapPublisher.reset();
        this->staticPublisher.reset();
        this->tfPublisher.reset();
        this->moveBase.reset();
        this->node.reset();
    }

    /// One period of the world: the robot where it is, on the bus, and the bus for 50 ms.
    void tick()
    {
        const hypha_msgs::RosTime stamp = hypha::toRosTime(hypha::now());
        ASSERT_TRUE(this->tfPublisher->send(
            move_base_test::stamped(move_base_test::planar(move_base_test::kOdomInMap), "map", "odom", stamp)));
        ASSERT_TRUE(this->tfPublisher->send(
            move_base_test::stamped(move_base_test::odomToBase(this->robot.pose), "odom", "base_link", stamp)));
        ASSERT_TRUE(this->odomPublisher->publish(this->robot.odometry(stamp)));
        if (this->ticks % 2 == 0) {
            ASSERT_TRUE(this->scanPublisher->publish(move_base_test::scanFrom(this->known, this->robot.pose, stamp)));
        }
        if (this->ticks % 20 == 0) {
            ASSERT_TRUE(this->mapPublisher->publish(this->known));
        }
        ++this->ticks;
        const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(50);
        while (std::chrono::steady_clock::now() < end) {
            ASSERT_TRUE(this->node->runFor(1_ms).ok());
        }
        this->robot.advance(this->command, 0.05);
    }

    void run(int count)
    {
        for (int i = 0; i < count && !this->HasFatalFailure(); ++i) {
            this->tick();
        }
    }

    bool ended() const
    {
        for (const auto& status : this->statuses) {
            if (status.state != MoveBaseStatus::ACTIVE && status.state != MoveBaseStatus::IDLE) {
                return true;
            }
        }
        return false;
    }

    nav_msgs::OccupancyGrid                          known;
    std::unique_ptr<move_base_test::ParameterFile>   parameters;
    std::optional<hypha::testing::Bus>                       node;
    std::unique_ptr<MoveBaseNode>                    moveBase;
    std::optional<hypha::TransformBroadcaster>       tfPublisher;
    std::optional<hypha::StaticTransformBroadcaster> staticPublisher;
    std::optional<hypha::testing::Publisher<nav_msgs::OccupancyGrid>>     mapPublisher;
    std::optional<hypha::testing::Publisher<sensor_msgs::LaserScan>>      scanPublisher;
    std::optional<hypha::testing::Publisher<nav_msgs::Odometry>>          odomPublisher;
    std::optional<hypha::testing::Publisher<geometry_msgs::PoseStamped>>  goalPublisher;
    std::optional<hypha::testing::Publisher<std_msgs::Empty>>             cancelPublisher;
    std::optional<hypha::testing::Subscriber<geometry_msgs::Twist>>       cmdSubscriber;
    std::optional<hypha::testing::Subscriber<MoveBaseStatus>>             statusSubscriber;
    std::optional<hypha::testing::Subscriber<nav_msgs::Path>>             planSubscriber;
    move_base_test::Robot                            robot{move_base_test::kStart};
    geometry_msgs::Twist                             command;
    int                                              commands{0};
    int                                              ticks{0};
    std::vector<MoveBaseStatus>                      statuses;
    std::vector<nav_msgs::Path>                      plans;
};

geometry_msgs::PoseStamped goalAt(const Pose& pose)
{
    geometry_msgs::PoseStamped goal;
    goal.header.frame_id = "map";
    goal.pose.position.x = pose.x;
    goal.pose.position.y = pose.y;
    goal.pose.orientation = move_base::Transform::fromPlanar(0.0, 0.0, pose.yaw).toMsg().rotation;
    return goal;
}

}  // namespace

// A goal on /move_base_simple/goal: the plan on the bus, the commands on /cmd_vel, the robot there,
// and the status that says so.
TEST_F(MoveBaseBus, ItDrivesTheRobotToAGoalOverTheBus)
{
    this->run(15);  // the map, the first scans and transforms
    const Pose goal{3.0, 2.0, 0.0};
    ASSERT_TRUE(this->goalPublisher->publish(goalAt(goal)));
    for (int i = 0; i < 500 && !this->ended() && !this->HasFatalFailure(); ++i) {
        this->tick();
    }
    ASSERT_TRUE(this->ended());
    EXPECT_EQ(this->statuses.back().state, MoveBaseStatus::SUCCEEDED) << this->statuses.back().text;
    EXPECT_NEAR(this->robot.pose.x, goal.x, 0.2);
    EXPECT_NEAR(this->robot.pose.y, goal.y, 0.2);
    EXPECT_GT(this->commands, 10);
    ASSERT_FALSE(this->plans.empty());
    EXPECT_EQ(this->plans.front().header.frame_id, "map");
    EXPECT_NEAR(this->plans.front().poses.back().pose.position.x, goal.x, 0.1);
    // the robot stands still at the end
    this->run(5);
    EXPECT_NEAR(this->robot.twist.linear.x, 0.0, 1e-9);
}

// A cancel on /move_base/cancel stops the robot and ends the goal.
TEST_F(MoveBaseBus, ACancelOnTheBusStopsTheRobot)
{
    this->run(15);
    ASSERT_TRUE(this->goalPublisher->publish(goalAt({3.0, 2.0, 0.0})));
    this->run(30);
    ASSERT_GT(std::fabs(this->robot.twist.linear.x), 0.01);
    ASSERT_TRUE(this->cancelPublisher->publish(std_msgs::Empty{}));
    this->run(6);
    ASSERT_TRUE(this->ended());
    EXPECT_EQ(this->statuses.back().state, MoveBaseStatus::PREEMPTED);
    EXPECT_NEAR(this->robot.twist.linear.x, 0.0, 1e-9);
    EXPECT_NEAR(this->robot.twist.angular.z, 0.0, 1e-9);
}

// The services over the bus: a client that is not the node asks for a plan, and for the costmaps to be cleared, on the
// request topics, and reads the replies of its ids.
TEST_F(MoveBaseBus, ItServesMakePlanAndClearCostmapsOverTheBus)
{
    using PlanCall = request_reply::Call<nav_msgs::GetPlan>;
    using PlanReply = request_reply::Reply<nav_msgs::GetPlan>;
    using ClearCall = request_reply::Call<std_srvs::Empty>;
    using ClearReply = request_reply::Reply<std_srvs::Empty>;
    auto make_plan = this->node->advertise<PlanCall>(hypha::Topic{"/move_base/make_plan/request"});
    auto clear = this->node->advertise<ClearCall>(hypha::Topic{"/move_base/clear_costmaps/request"});
    std::vector<PlanReply>  plans;
    std::vector<ClearReply> clears;
    auto planReplies = this->node->subscribe<PlanReply>(hypha::Topic{"/move_base/make_plan/reply"}, Collect<PlanReply>{&plans});
    auto clearReplies = this->node->subscribe<ClearReply>(hypha::Topic{"/move_base/clear_costmaps/reply"}, Collect<ClearReply>{&clears});
    this->run(15);

    PlanCall call;
    call.id = 11;
    call.request.goal = goalAt({3.0, 2.0, 0.0});
    ASSERT_TRUE(make_plan.publish(call));
    ClearCall clearing;
    clearing.id = 12;
    ASSERT_TRUE(clear.publish(clearing));
    for (int i = 0; i < 20 && (plans.empty() || clears.empty()) && !this->HasFatalFailure(); ++i) {
        this->tick();
    }
    ASSERT_EQ(plans.size(), 1U);
    EXPECT_EQ(plans.front().id, 11U);
    EXPECT_TRUE(plans.front().ok()) << plans.front().error;
    EXPECT_GT(plans.front().response.plan.poses.size(), 20U);
    ASSERT_EQ(clears.size(), 1U);
    EXPECT_EQ(clears.front().id, 12U);
    EXPECT_TRUE(clears.front().ok());
}
