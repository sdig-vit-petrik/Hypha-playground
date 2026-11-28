// The plant's step without a bus: hypha::testing::StepHarness runs Ur5eSim::step() on the targets
// the test delivers, against the real UR5e model of mujoco_menagerie. The clock driver is not
// part of a step (test_ur5e_closed_loop.cpp has it). The parameter file is config/ur5e_sim.toml.

#include <hypha/hypha.h>
#include <hypha/testing.h>

#include "parameter_file.h"
#include "ur5e_demo/ur5e_sim.h"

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
constexpr int64_t kStart = 10'000 * kMilli;
constexpr std::array<double, 6> kHome{-1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0.0};

hypha::CycleTime stepAt(int index)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(kStart + index * kMilli);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

class Ur5eSimStep : public ::testing::Test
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

    void build(const std::string& overrides)
    {
        this->clear();
        this->parameters = std::make_unique<ur5e_test::ParameterFile>(UR5E_SIM_CONFIG, overrides);
        this->configuration = std::make_unique<hypha::ConfigContext>(this->parameters->path());
        this->node = std::make_unique<Ur5eSim>();
        this->harness = std::make_unique<hypha::testing::StepHarness>(*this->node);
        this->index = 0;
    }

    /// Runs @p count steps and keeps the last state.
    void run(int count)
    {
        for (int i = 0; i < count; ++i) {
            this->harness->step(*this->node, stepAt(this->index++));
            const auto& sent = this->harness->sent(this->node->joint_states);
            ASSERT_EQ(sent.size(), 1U);
            this->state = sent[0];
            if (!this->harness->sent(this->node->robot_description).empty()) {
                this->descriptions.push_back(this->harness->sent(this->node->robot_description)[0].data);
            }
            if (!this->harness->sent(this->node->tcp_pose).empty()) {
                this->tcp = this->harness->sent(this->node->tcp_pose)[0];
            }
        }
    }

    /// Commands the targets @p q, sent at the first step (it goes silent after silence_ms).
    void command(const std::vector<std::string>& names, const std::vector<double>& q)
    {
        sensor_msgs::JointState message;
        message.name = names;
        message.position = q;
        this->harness->deliver(this->node->joint_command, message, Time::fromNanos(kStart + this->index * kMilli));
    }

    std::vector<std::string> joints() const
    {
        return this->node->jointNames();
    }

    std::unique_ptr<ur5e_test::ParameterFile>    parameters;
    std::unique_ptr<hypha::ConfigContext>        configuration;
    std::unique_ptr<Ur5eSim>                     node;
    std::unique_ptr<hypha::testing::StepHarness> harness;
    int                                          index{0};
    sensor_msgs::JointState                      state;
    geometry_msgs::PoseStamped                   tcp;
    std::vector<std::string>                     descriptions;
};

}  // namespace

TEST_F(Ur5eSimStep, TheArmIsTheSixJointsOfTheModelInOrder)
{
    const std::vector<std::string> expected{"shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                                            "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint"};
    EXPECT_EQ(this->joints(), expected);
}

TEST_F(Ur5eSimStep, EachStepSendsTheStateOfTheArmStampedWithTheStep)
{
    this->run(3);
    ASSERT_EQ(this->state.name.size(), 6U);
    ASSERT_EQ(this->state.position.size(), 6U);
    ASSERT_EQ(this->state.velocity.size(), 6U);
    ASSERT_EQ(this->state.effort.size(), 6U);
    EXPECT_EQ(this->state.name, this->joints());
    EXPECT_EQ(this->state.header.stamp.secs, 10U);
    EXPECT_EQ(this->state.header.stamp.nsecs, 2U * 1'000'000U);
    for (size_t i = 0; i < 6; ++i) {
        EXPECT_NEAR(this->state.position[i], kHome[i], 1e-4) << i;
    }
}

TEST_F(Ur5eSimStep, TheTimestepOfTheModelIsTheClockStep)
{
    EXPECT_DOUBLE_EQ(this->node->model()->opt.timestep, 0.001);
    this->build("substeps = 4");
    EXPECT_DOUBLE_EQ(this->node->model()->opt.timestep, 0.00025);
}

TEST_F(Ur5eSimStep, TheDescriptionOfTheArmIsSentOnceWithItsMeshesFoundByUrl)
{
    this->run(5);
    ASSERT_EQ(this->descriptions.size(), 1U);
    const std::string& urdf = this->descriptions[0];
    EXPECT_NE(urdf.find("<robot name=\"ur5e\">"), std::string::npos);
    EXPECT_EQ(urdf.find("{assets}"), std::string::npos);
    const size_t at = urdf.find("file://");
    ASSERT_NE(at, std::string::npos);
    const size_t end = urdf.find("\"", at);
    const std::string url = urdf.substr(at, end - at);
    EXPECT_NE(url.find("/universal_robots_ur5e/assets/"), std::string::npos) << url;
    EXPECT_TRUE(std::filesystem::exists(url.substr(7))) << url;   // the mesh is where the URL says
}

TEST_F(Ur5eSimStep, TheArmHoldsItsPoseWithoutACommand)
{
    this->run(2000);
    for (size_t i = 0; i < 6; ++i) {
        EXPECT_NEAR(this->state.position[i], kHome[i], 1e-4) << i;
        EXPECT_NEAR(this->state.velocity[i], 0.0, 1e-3) << i;
    }
}

TEST_F(Ur5eSimStep, WithoutGravityCompensationTheServosSagUnderTheWeightOfTheArm)
{
    this->build("gravity_compensation = false");
    this->run(2000);
    // the shoulder lift carries the arm: a PD servo droops by torque / gain
    EXPECT_GT(std::abs(this->state.position[1] - kHome[1]), 5e-3);
}

TEST_F(Ur5eSimStep, TheArmFollowsATargetAndKeepsItAfterTheCommandWentSilent)
{
    const std::vector<double> target{-1.2, -1.9, 1.9, -1.4, -1.7, 0.4};
    this->command(this->joints(), target);
    this->run(3000);   // 3 s: the command is stale after 0.5 s
    for (size_t i = 0; i < 6; ++i) {
        EXPECT_NEAR(this->state.position[i], target[i], 2e-3) << i;
        EXPECT_NEAR(this->state.velocity[i], 0.0, 1e-2) << i;
    }
}

TEST_F(Ur5eSimStep, ATargetIsFollowedWithALagAndNoJump)
{
    this->command(this->joints(), {-0.5, -1.5708, 1.5708, -1.5708, -1.5708, 0.0});
    double largestStep = 0.0;
    double previous = kHome[0];
    for (int i = 0; i < 200; ++i) {
        this->run(1);
        largestStep = std::max(largestStep, std::abs(this->state.position[0] - previous));
        previous = this->state.position[0];
    }
    EXPECT_GT(this->state.position[0], kHome[0] + 0.1);   // it moves
    EXPECT_LT(this->state.position[0], -0.5 + 1e-9);      // and has not overshot in 0.2 s
    EXPECT_LT(largestStep, 0.01);                          // by no more than 10 mrad a millisecond
    EXPECT_GT(std::abs(this->state.effort[0]), 1.0);       // the servo pushes
}

TEST_F(Ur5eSimStep, ATargetNamesOnlyTheJointsItMovesAndTheOthersKeepTheirs)
{
    this->command({"elbow_joint", "no_such_joint"}, {1.3, 9.0});
    this->run(3000);
    EXPECT_NEAR(this->state.position[2], 1.3, 2e-3);
    for (size_t i : {0U, 1U, 3U, 4U, 5U}) {
        EXPECT_NEAR(this->state.position[i], kHome[i], 5e-3) << i;
    }
}

TEST_F(Ur5eSimStep, ATargetThatIsNoNumberIsNotObeyed)
{
    this->command({"elbow_joint", "wrist_1_joint"}, {std::nan(""), -1.0});
    this->run(3000);
    EXPECT_NEAR(this->state.position[2], kHome[2], 5e-3);
    EXPECT_NEAR(this->state.position[3], -1.0, 2e-3);
    for (const double value : this->state.position) {
        EXPECT_FALSE(std::isnan(value));
    }
}

// MuJoCo's own forward kinematics of the tool site, in the frame of the base.
TEST_F(Ur5eSimStep, TheToolPoseIsTheSiteOfTheModel)
{
    this->run(2);
    EXPECT_EQ(this->tcp.header.frame_id, "base_link");
    EXPECT_EQ(this->tcp.header.stamp.nsecs, 1U * 1'000'000U);
    EXPECT_NEAR(this->tcp.pose.position.x, -0.134, 1e-3);
    EXPECT_NEAR(this->tcp.pose.position.y, 0.492, 1e-3);
    EXPECT_NEAR(this->tcp.pose.position.z, 0.488, 1e-3);
    // the tool points down: a half turn about x
    EXPECT_NEAR(std::abs(this->tcp.pose.orientation.x), 1.0, 1e-4);
    EXPECT_NEAR(this->tcp.pose.orientation.w, 0.0, 1e-4);
}

TEST_F(Ur5eSimStep, TheToolPoseIsOptional)
{
    this->build("[ports.outputs.tcp_pose]\ntopic = \"\"");
    EXPECT_FALSE(this->node->tcp_pose.enabled());
    this->run(3);
    EXPECT_EQ(this->state.position.size(), 6U);
}

TEST_F(Ur5eSimStep, TheSameTargetsGiveTheSameStates)
{
    auto run = [this] {
        this->build("");
        this->command(this->joints(), {-1.2, -1.9, 1.9, -1.4, -1.7, 0.4});
        this->run(500);
        return this->state.position;
    };
    EXPECT_EQ(run(), run());   // bit for bit
}

TEST_F(Ur5eSimStep, ParametersThatGiveNoPlantAreRefused)
{
    EXPECT_THROW(this->build("model_file = \"/no/such/ur5e.xml\""), hypha::ConfigError);
    EXPECT_THROW(this->build("urdf_file = \"/no/such/ur5e.urdf\""), hypha::ConfigError);
    EXPECT_THROW(this->build("tcp_site = \"no_such_site\""), hypha::ConfigError);
    EXPECT_THROW(this->build("substeps = 0"), hypha::ConfigError);
    EXPECT_THROW(this->build("initial_positions = [0.0, 0.0]"), hypha::ConfigError);
    EXPECT_THROW(this->build("[clock]\nperiod_ms = 0"), hypha::ConfigError);
    EXPECT_THROW(this->build("[clock]\nparticipants = []"), hypha::ConfigError);
}
