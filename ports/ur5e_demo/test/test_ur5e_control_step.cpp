// The controller's step without a bus: hypha::testing::StepHarness runs Ur5eControl::step() on the
// joint states the test delivers. The plant here is ideal: each step's measurement is the
// command of the step before, which is the arm that follows its command exactly. The tests
// check what Ruckig and KDL are there for: a trajectory inside the limits that reaches the
// poses of the waypoints. The parameter file is config/ur5e_control.toml.

#include <hypha/hypha.h>
#include <hypha/testing.h>

#include "parameter_file.h"
#include "ur5e_demo/ur5e_control.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace {

using namespace ur5e_demo;
using hypha::Time;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 100'000 * kMilli;  // 100 s
constexpr double  kDt = 0.001;
constexpr Joints  kHome{-1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0.0};

hypha::CycleTime stepAt(int index)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(kStart + index * kMilli);
    time.stamp = hypha::toRosTime(time.now);
    if (index > 0) {
        time.dt = hypha::Duration::fromNanos(kMilli);
    }
    return time;
}

sensor_msgs::JointState stateOf(const std::vector<std::string>& names, const Joints& q)
{
    sensor_msgs::JointState state;
    state.name = names;
    state.position.assign(q.begin(), q.end());
    return state;
}

class Ur5eControlStep : public ::testing::Test
{
  protected:
    void SetUp() override
    {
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

    /// Builds the node on the shipped parameter file with @p overrides.
    void build(const std::string& overrides)
    {
        this->clear();
        this->parameters = std::make_unique<ur5e_test::ParameterFile>(UR5E_CONTROL_CONFIG, overrides);
        this->configuration = std::make_unique<hypha::ConfigContext>(this->parameters->path());
        this->node = std::make_unique<Ur5eControl>();
        this->harness = std::make_unique<hypha::testing::StepHarness>(*this->node);
        this->names = this->node->kinematics().jointNames();
        this->measured = kHome;
        this->index = 0;
        this->commands.clear();
        this->velocities.clear();
    }

    /// One step on the measurement of the arm (the last command, or home before any).
    void step()
    {
        this->harness->deliver(
            this->node->joint_states, {stateOf(this->names, this->measured)}, stepAt(this->index).now);
        this->harness->step(*this->node, stepAt(this->index));
        ++this->index;
        const auto& sent = this->harness->sent(this->node->joint_command);
        if (sent.size() == 1) {
            Joints command{};
            Joints velocity{};
            for (size_t i = 0; i < kJoints; ++i) {
                command[i] = sent[0].position[i];
                velocity[i] = sent[0].velocity[i];
            }
            this->measured = command;
            this->commands.push_back(command);
            this->velocities.push_back(velocity);
        }
    }

    void run(int steps)
    {
        for (int i = 0; i < steps; ++i) {
            this->step();
        }
    }

    /// Steps until @p done or @p limit steps; returns whether it was done.
    template <typename Done>
    bool runUntil(int limit, Done done)
    {
        for (int i = 0; i < limit; ++i) {
            this->step();
            if (done()) {
                return true;
            }
        }
        return false;
    }

    /// The finite difference of order @p order of joint @p joint of the commands at @p k.
    double difference(size_t joint, size_t k, int order) const
    {
        const auto& c = this->commands;
        switch (order) {
            case 1: return (c[k + 1][joint] - c[k][joint]) / kDt;
            case 2: return (c[k + 2][joint] - 2.0 * c[k + 1][joint] + c[k][joint]) / (kDt * kDt);
            default:
                return (c[k + 3][joint] - 3.0 * c[k + 2][joint] + 3.0 * c[k + 1][joint] - c[k][joint]) / (kDt * kDt * kDt);
        }
    }

    std::unique_ptr<ur5e_test::ParameterFile>    parameters;
    std::unique_ptr<hypha::ConfigContext>        configuration;
    std::unique_ptr<Ur5eControl>                 node;
    std::unique_ptr<hypha::testing::StepHarness> harness;
    std::vector<std::string>                     names;
    Joints                                       measured{};
    int                                          index{0};
    std::vector<Joints>                          commands;
    std::vector<Joints>                          velocities;
};

}  // namespace

TEST_F(Ur5eControlStep, NothingIsSentBeforeTheFirstJointState)
{
    this->harness->step(*this->node, stepAt(0));  // no sample: a fallback step
    EXPECT_TRUE(this->harness->sent(this->node->joint_command).empty());
    EXPECT_EQ(this->node->phase(), Ur5eControl::Phase::WaitingForState);
}

TEST_F(Ur5eControlStep, TheTrajectoryStartsAtRestWhereTheArmIs)
{
    this->step();
    ASSERT_EQ(this->commands.size(), 1U);
    for (size_t i = 0; i < kJoints; ++i) {
        // the first waypoint is the home pose itself: the arm barely moves in the first step
        EXPECT_NEAR(this->commands[0][i], kHome[i], 1e-4) << i;
        EXPECT_NEAR(this->velocities[0][i], 0.0, 1e-2) << i;
    }
    EXPECT_NE(this->node->phase(), Ur5eControl::Phase::WaitingForState);
}

TEST_F(Ur5eControlStep, TheMessagesCarryTheNamesOfTheJointsAndTheStepsStamp)
{
    this->step();
    const auto& sent = this->harness->sent(this->node->joint_command);
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(sent[0].name, this->names);
    EXPECT_EQ(sent[0].position.size(), kJoints);
    EXPECT_EQ(sent[0].velocity.size(), kJoints);
    EXPECT_EQ(sent[0].header.stamp.secs, 100U);
    EXPECT_EQ(this->names[0], "shoulder_pan_joint");
}

// What Ruckig is for: the trajectory of the whole program, 25 s, inside the limits of every joint.
TEST_F(Ur5eControlStep, TheProgramStaysInsideTheVelocityAccelerationAndJerkLimits)
{
    this->run(25'000);
    ASSERT_GT(this->commands.size(), 24'000U);
    const double velocity[] = {1.2, 1.2, 1.2, 1.5, 1.5, 1.5};
    const double acceleration[] = {3.0, 3.0, 3.0, 4.0, 4.0, 4.0};
    const double jerk[] = {15.0, 15.0, 15.0, 20.0, 20.0, 20.0};
    double       fastest = 0.0;
    for (size_t k = 0; k + 3 < this->commands.size(); ++k) {
        for (size_t joint = 0; joint < kJoints; ++joint) {
            EXPECT_LE(std::abs(this->difference(joint, k, 1)), velocity[joint] * 1.01) << "step " << k << " joint " << joint;
            EXPECT_LE(std::abs(this->difference(joint, k, 2)), acceleration[joint] * 1.02) << "step " << k << " joint " << joint;
            EXPECT_LE(std::abs(this->difference(joint, k, 3)), jerk[joint] * 1.05) << "step " << k << " joint " << joint;
            fastest = std::max(fastest, std::abs(this->difference(joint, k, 1)) / velocity[joint]);
        }
    }
    // the limits are used: the trajectories are not slower than they have to be
    EXPECT_GT(fastest, 0.7);
}

TEST_F(Ur5eControlStep, TheArmReachesEachWaypointAndStandsThereForItsDwell)
{
    const std::vector<Waypoint>& waypoints = this->node->waypoints();
    ASSERT_EQ(waypoints.size(), 6U);
    std::vector<bool> reached(waypoints.size(), false);
    size_t            seen = 0;
    for (int i = 0; i < 30'000 && seen < waypoints.size() + 1; ++i) {
        this->step();
        if (this->node->phase() == Ur5eControl::Phase::Dwelling && this->node->waypoint().has_value()) {
            const size_t w = *this->node->waypoint();
            if (!reached[w]) {
                reached[w] = true;
                const KDL::Frame tool = this->node->kinematics().forward(this->node->command());
                const KDL::Frame wanted = toFrame(waypoints[w].pose);
                const KDL::Twist error = KDL::diff(tool, wanted);
                EXPECT_LT(error.vel.Norm(), 1e-5) << "waypoint " << w;
                EXPECT_LT(error.rot.Norm(), 1e-5) << "waypoint " << w;
                ++seen;
            }
        }
    }
    EXPECT_EQ(std::count(reached.begin(), reached.end(), true), 6);
    EXPECT_GE(this->node->visits(), 5U);
}

TEST_F(Ur5eControlStep, TheArmStandsStillForTheDwellOfAWaypoint)
{
    this->run(30'000);
    // runs of identical commands: a dwell of 0.5 s is 500 steps
    size_t longRuns = 0;
    size_t run = 1;
    for (size_t k = 1; k < this->commands.size(); ++k) {
        if (this->commands[k] == this->commands[k - 1]) {
            ++run;
        } else {
            if (run >= 495) {
                ++longRuns;
            }
            run = 1;
        }
    }
    EXPECT_GE(longRuns, 6U);
    // and no dwell is longer than 0.5 s plus a step or two: the arm goes on
    size_t longest = 1;
    run = 1;
    for (size_t k = 1; k < this->commands.size(); ++k) {
        run = this->commands[k] == this->commands[k - 1] ? run + 1 : 1;
        longest = std::max(longest, run);
    }
    EXPECT_LE(longest, 505U);
}

TEST_F(Ur5eControlStep, TheProgramGoesRoundAgain)
{
    this->run(60'000);
    EXPECT_GT(this->node->visits(), 12U);   // twice round the six waypoints
}

TEST_F(Ur5eControlStep, WithoutALoopTheArmStopsAtTheLastWaypoint)
{
    this->build("loop = false");
    this->run(40'000);
    EXPECT_EQ(this->node->visits(), 6U);
    EXPECT_EQ(this->node->phase(), Ur5eControl::Phase::Dwelling);
    const Joints stopped = this->node->command();
    this->run(2000);
    EXPECT_EQ(this->node->command(), stopped);
    const KDL::Twist error = KDL::diff(this->node->kinematics().forward(stopped), toFrame(this->node->waypoints().back().pose));
    EXPECT_LT(error.vel.Norm(), 1e-5);
}

TEST_F(Ur5eControlStep, TheTargetPoseIsSentWhenTheTargetChanges)
{
    this->step();
    ASSERT_EQ(this->harness->sent(this->node->target_pose).size(), 1U);
    const auto& first = this->harness->sent(this->node->target_pose)[0];
    EXPECT_EQ(first.header.frame_id, "base_link");
    EXPECT_NEAR(first.pose.position.x, -0.134, 1e-9);
    EXPECT_NEAR(first.pose.position.y, 0.492, 1e-9);
    // no change, no message
    this->step();
    EXPECT_TRUE(this->harness->sent(this->node->target_pose).empty());
    // the next waypoint after the dwell of 0.5 s
    ASSERT_TRUE(this->runUntil(2000, [this] { return !this->harness->sent(this->node->target_pose).empty(); }));
    EXPECT_NEAR(this->harness->sent(this->node->target_pose)[0].pose.position.x, 0.15, 1e-9);
}

// A pose on /goal replaces the waypoint at once, from where the arm is: the motion does not jump.
TEST_F(Ur5eControlStep, AGoalInTheMiddleOfAMotionIsReachedWithoutAJump)
{
    // run into the motion to the second waypoint
    ASSERT_TRUE(this->runUntil(5000, [this] { return this->node->phase() == Ur5eControl::Phase::Moving && this->node->visits() >= 1 && this->commands.size() > 700; }));
    this->run(100);
    const size_t before = this->commands.size();

    geometry_msgs::PoseStamped goal;
    goal.header.frame_id = "base_link";
    goal.pose.position.x = -0.25;
    goal.pose.position.y = 0.40;
    goal.pose.position.z = 0.35;
    goal.pose.orientation.x = 1.0;  // the tool down: a half turn about x
    this->harness->deliver(this->node->goal, goal, stepAt(this->index).now);
    this->run(8000);

    // the position, the velocity and the acceleration are continuous through the change
    const double velocity[] = {1.2, 1.2, 1.2, 1.5, 1.5, 1.5};
    const double acceleration[] = {3.0, 3.0, 3.0, 4.0, 4.0, 4.0};
    for (size_t k = before - 5; k + 3 < before + 200; ++k) {
        for (size_t joint = 0; joint < kJoints; ++joint) {
            EXPECT_LE(std::abs(this->difference(joint, k, 1)), velocity[joint] * 1.01) << "step " << k;
            EXPECT_LE(std::abs(this->difference(joint, k, 2)), acceleration[joint] * 1.02) << "step " << k;
        }
    }
    // the goal is reached
    bool reached = false;
    for (size_t k = before; k < this->commands.size(); ++k) {
        const KDL::Frame tool = this->node->kinematics().forward(this->commands[k]);
        if (std::abs(tool.p.x() + 0.25) < 1e-5 && std::abs(tool.p.y() - 0.40) < 1e-5 && std::abs(tool.p.z() - 0.35) < 1e-5) {
            reached = true;
            break;
        }
    }
    EXPECT_TRUE(reached);
}

TEST_F(Ur5eControlStep, TheWaypointsGoOnAfterAGoal)
{
    this->run(1000);
    geometry_msgs::PoseStamped goal;
    goal.pose.position.x = -0.25;
    goal.pose.position.y = 0.40;
    goal.pose.position.z = 0.35;
    goal.pose.orientation.x = 1.0;
    this->harness->deliver(this->node->goal, goal, stepAt(this->index).now);
    const size_t visits = this->node->visits();
    this->run(30'000);
    EXPECT_GT(this->node->visits(), visits + 3);
}

TEST_F(Ur5eControlStep, AGoalThatCannotBeReachedOrIsInAnotherFrameIsIgnored)
{
    this->run(100);
    const size_t targets = this->harness->sent(this->node->target_pose).size();
    geometry_msgs::PoseStamped far;
    far.pose.position.x = 3.0;
    far.pose.orientation.x = 1.0;
    this->harness->deliver(this->node->goal, far, stepAt(this->index).now);
    this->run(10);
    geometry_msgs::PoseStamped elsewhere;
    elsewhere.header.frame_id = "map";
    elsewhere.pose.position.x = 0.2;
    elsewhere.pose.position.y = 0.4;
    elsewhere.pose.position.z = 0.4;
    elsewhere.pose.orientation.x = 1.0;
    this->harness->deliver(this->node->goal, elsewhere, stepAt(this->index).now);
    this->run(10);
    EXPECT_EQ(this->harness->sent(this->node->target_pose).size(), targets);
    // the program was not disturbed
    ASSERT_TRUE(this->runUntil(3000, [this] { return this->node->visits() >= 2; }));
}

TEST_F(Ur5eControlStep, AWaypointThatCannotBeReachedIsSkipped)
{
    this->build(R"(
loop = false
[[waypoints]]
position = [-0.134, 0.492, 0.488]
rpy = [3.14159265, 0.0, 0.0]
dwell_s = 0.1
[[waypoints]]
position = [3.0, 0.0, 0.5]
rpy = [3.14159265, 0.0, 0.0]
dwell_s = 0.1
[[waypoints]]
position = [0.15, 0.50, 0.30]
rpy = [3.14159265, 0.0, 0.0]
dwell_s = 0.1
)");
    ASSERT_EQ(this->node->waypoints().size(), 3U);
    this->run(6000);
    EXPECT_EQ(this->node->visits(), 2U);   // the first and the third
    const KDL::Twist error = KDL::diff(this->node->kinematics().forward(this->node->command()), toFrame(this->node->waypoints()[2].pose));
    EXPECT_LT(error.vel.Norm(), 1e-5);
}

TEST_F(Ur5eControlStep, AFallbackStepAndABadJointStateMoveNothing)
{
    this->run(10);
    const size_t count = this->commands.size();
    const Joints last = this->node->command();
    this->harness->step(*this->node, stepAt(this->index++));   // a fallback step: no sample
    EXPECT_TRUE(this->harness->sent(this->node->joint_command).empty());

    sensor_msgs::JointState partial = stateOf(this->names, this->measured);
    partial.name.pop_back();
    partial.position.pop_back();
    this->harness->deliver(this->node->joint_states, {partial}, stepAt(this->index).now);
    this->harness->step(*this->node, stepAt(this->index++));
    EXPECT_TRUE(this->harness->sent(this->node->joint_command).empty());

    sensor_msgs::JointState notANumber = stateOf(this->names, this->measured);
    notANumber.position[2] = std::nan("");
    this->harness->deliver(this->node->joint_states, {notANumber}, stepAt(this->index).now);
    this->harness->step(*this->node, stepAt(this->index++));
    EXPECT_TRUE(this->harness->sent(this->node->joint_command).empty());
    EXPECT_EQ(this->commands.size(), count);
    EXPECT_EQ(this->node->command(), last);

    // the joints may come in any order, with others among them
    sensor_msgs::JointState shuffled = stateOf(this->names, this->measured);
    std::reverse(shuffled.name.begin(), shuffled.name.end());
    std::reverse(shuffled.position.begin(), shuffled.position.end());
    shuffled.name.push_back("gripper");
    shuffled.position.push_back(0.5);
    this->harness->deliver(this->node->joint_states, {shuffled}, stepAt(this->index).now);
    this->harness->step(*this->node, stepAt(this->index++));
    EXPECT_EQ(this->harness->sent(this->node->joint_command).size(), 1U);
}

TEST_F(Ur5eControlStep, TheShippedWaypointsAreReachableOneFromTheOther)
{
    Kinematics& kinematics = this->node->kinematics();
    Joints      seed = kHome;
    for (int round = 0; round < 2; ++round) {
        for (const Waypoint& waypoint : this->node->waypoints()) {
            const std::optional<Joints> solved = kinematics.inverse(toFrame(waypoint.pose), seed);
            ASSERT_TRUE(solved.has_value()) << waypoint.pose.position[0] << ", " << waypoint.pose.position[1];
            seed = *solved;
        }
    }
}

TEST_F(Ur5eControlStep, ParametersOutOfRangeAreRefused)
{
    EXPECT_THROW(this->build("period_ms = 0"), hypha::ConfigError);
    EXPECT_THROW(this->build("goal_hold_s = -1.0"), hypha::ConfigError);
    EXPECT_THROW(this->build("[limits]\nvelocity = [1.2, 1.2, 1.2, 1.5, 1.5, 0.0]"), hypha::ConfigError);
    EXPECT_THROW(this->build("[limits]\njerk = [1.0]"), hypha::ConfigError);
    EXPECT_THROW(this->build("frame_id = \"\""), hypha::ConfigError);
}
