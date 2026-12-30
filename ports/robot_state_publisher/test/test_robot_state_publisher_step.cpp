// The node's step without a bus: hypha::testing::StepHarness runs JointStateListener::step()
// on the JointStates the test delivers and keeps what it sends on /tf and /tf_static. Each
// test writes the parameter file it needs, as upstream's launch files set parameters.

#include <hypha/hypha.h>
#include <hypha/tf/transforms.h>
#include <hypha/tf/testing.h>
#include <hypha/testing.h>

#include "parameter_file.h"
#include "pr2_joint_states.h"
#include "robot_state_publisher/joint_state_listener.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace {

using geometry_msgs::TransformStamped;
using hypha::Time;
using robot_state_publisher::JointStateListener;
using sensor_msgs::JointState;
using tf2_msgs::TFMessage;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kSecond = 1'000 * kMilli;
constexpr double  kEps = 0.01;  // EPS of upstream's tests

hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

JointState jointState(int64_t stampNanos, const std::string& name, double position)
{
    JointState state;
    state.header.stamp = hypha::toRosTime(Time::fromNanos(stampNanos));
    state.name = {name};
    state.position = {position};
    return state;
}

/// The tests' parameter file: the URDF and the node's own parameters, then the ports.
class RobotStatePublisherStep : public ::testing::Test
{
  protected:
    /// Builds the node on @p urdf (a file of this directory, or XML text) with @p parameters,
    /// root keys of the TOML file such as `use_tf_static = false`.
    void build(const std::string& urdf, const std::string& parameters = "")
    {
        this->clear();
        this->parameters = std::make_unique<rsp_test::ParameterFile>(urdf, parameters);
        this->configuration = std::make_unique<hypha::ConfigContext>(this->parameters->path());
        this->node = std::make_unique<JointStateListener>();
        this->harness = std::make_unique<hypha::testing::StepHarness>(*this->node);
    }

    void clear()
    {
        this->harness.reset();
        this->node.reset();
        this->configuration.reset();
        this->parameters.reset();
    }

    void TearDown() override
    {
        this->clear();
    }

    /// One step at @p nanos with the JointState @p state, as the trigger of that sample.
    void stepWith(int64_t nanos, const JointState& state)
    {
        this->harness->deliver(this->node->joint_states, {state}, Time::fromNanos(nanos));
        this->harness->step(*this->node, stepAt(nanos));
    }

    /// One step at @p nanos with no sample: the fallback step.
    void stepIdle(int64_t nanos)
    {
        this->harness->step(*this->node, stepAt(nanos));
    }

    const std::vector<TFMessage>& tf() const
    {
        return this->harness->sent(this->node->tf);
    }

    const std::vector<TFMessage>& tfStatic() const
    {
        return this->harness->sent(this->node->tf_static);
    }

    std::unique_ptr<rsp_test::ParameterFile>     parameters;
    std::unique_ptr<hypha::ConfigContext>        configuration;
    std::unique_ptr<JointStateListener>          node;
    std::unique_ptr<hypha::testing::StepHarness> harness;
};

}  // namespace

// test_one_link: nothing to publish, and no joint state is needed to say so.
TEST_F(RobotStatePublisherStep, ARobotOfOneLinkPublishesNothing)
{
    this->build("one_link.urdf");
    this->stepIdle(10 * kSecond);
    EXPECT_TRUE(this->tfStatic().empty());
    EXPECT_TRUE(this->tf().empty());
}

// test_two_links_fixed_joint: the fixed joint is on /tf_static without a joint state, once,
// stamped with the time of the step.
TEST_F(RobotStatePublisherStep, TheFixedJointsAreSentOnceOnTfStatic)
{
    this->build("two_links_fixed_joint.urdf");
    EXPECT_TRUE(this->node->usingTfStatic());

    this->stepIdle(10 * kSecond);
    ASSERT_EQ(this->tfStatic().size(), 1U);
    ASSERT_EQ(this->tfStatic()[0].transforms.size(), 1U);
    const TransformStamped& fixed = this->tfStatic()[0].transforms[0];
    EXPECT_EQ(fixed.header.frame_id, "link1");
    EXPECT_EQ(fixed.child_frame_id, "link2");
    EXPECT_EQ(fixed.header.stamp.secs, 10U);
    EXPECT_NEAR(fixed.transform.translation.x, 5.0, kEps);
    EXPECT_TRUE(this->tf().empty());

    // later steps, with a joint state or without, do not send it again
    this->stepIdle(10 * kSecond + 20 * kMilli);
    this->stepWith(10 * kSecond + 40 * kMilli, jointState(10 * kSecond + 40 * kMilli, "joint1", 1.0));
    EXPECT_TRUE(this->tfStatic().empty());
    EXPECT_TRUE(this->tf().empty());  // joint1 is fixed: a joint state does not move it
}

// The first step may be a JointState's too: both go out in it.
TEST_F(RobotStatePublisherStep, TheFirstStepMayBeAJointStatesAndSendsBoth)
{
    this->build(rsp_test::kArm);
    this->stepWith(10 * kSecond, jointState(10 * kSecond, "shoulder", 0.5));
    ASSERT_EQ(this->tfStatic().size(), 1U);
    EXPECT_EQ(this->tfStatic()[0].transforms.at(0).child_frame_id, "mount");
    ASSERT_EQ(this->tf().size(), 1U);
}

// test_two_links_moving_joint: the moving joint is on /tf, stamped with the JointState's
// own stamp, not the time of the step.
TEST_F(RobotStatePublisherStep, AMovingJointIsSentOnTfWithTheStampOfItsJointState)
{
    this->build("two_links_moving_joint.urdf");
    this->stepIdle(10 * kSecond);
    EXPECT_TRUE(this->tfStatic().empty());
    EXPECT_TRUE(this->tf().empty());

    // the sample reaches the step a little after it was stamped
    this->stepWith(10 * kSecond + 70 * kMilli, jointState(10 * kSecond + 50 * kMilli, "joint1", M_PI));
    ASSERT_EQ(this->tf().size(), 1U);
    ASSERT_EQ(this->tf()[0].transforms.size(), 1U);
    const TransformStamped& moving = this->tf()[0].transforms[0];
    EXPECT_EQ(moving.header.frame_id, "link1");
    EXPECT_EQ(moving.child_frame_id, "link2");
    EXPECT_EQ(moving.header.stamp.secs, 10U);
    EXPECT_EQ(moving.header.stamp.nsecs, 50U * 1'000'000U);
    EXPECT_NEAR(moving.transform.translation.x, 5.0, kEps);
    EXPECT_NEAR(moving.transform.translation.y, 0.0, kEps);
    EXPECT_NEAR(moving.transform.translation.z, 0.0, kEps);
    EXPECT_TRUE(this->tfStatic().empty());
}

// publish_frequency: 50 Hz (default) is one transform per 20 ms and joint.
TEST_F(RobotStatePublisherStep, JointStatesCloserThanThePublishIntervalAreNotPublished)
{
    this->build("two_links_moving_joint.urdf");
    this->stepWith(10 * kSecond, jointState(10 * kSecond, "joint1", 0.1));
    EXPECT_EQ(this->tf().size(), 1U);

    this->stepWith(10 * kSecond + 10 * kMilli, jointState(10 * kSecond + 10 * kMilli, "joint1", 0.2));
    EXPECT_TRUE(this->tf().empty());  // 10 ms after the last published

    this->stepWith(10 * kSecond + 19 * kMilli, jointState(10 * kSecond + 19 * kMilli, "joint1", 0.3));
    EXPECT_TRUE(this->tf().empty());

    // 20 ms after the last published stamp (not after the last received): published
    this->stepWith(10 * kSecond + 20 * kMilli, jointState(10 * kSecond + 20 * kMilli, "joint1", 0.4));
    ASSERT_EQ(this->tf().size(), 1U);
    // 0.4 rad about x, after the yaw of 1.57 of the origin
    EXPECT_NEAR(
        this->tf()[0].transforms[0].transform.rotation.x, std::cos(1.57 / 2.0) * std::sin(0.2), 1e-9);
}

TEST_F(RobotStatePublisherStep, ThePublishFrequencyIsAParameter)
{
    this->build("two_links_moving_joint.urdf", "publish_frequency = 2.0");
    this->stepWith(10 * kSecond, jointState(10 * kSecond, "joint1", 0.1));
    EXPECT_EQ(this->tf().size(), 1U);
    this->stepWith(10 * kSecond + 400 * kMilli, jointState(10 * kSecond + 400 * kMilli, "joint1", 0.2));
    EXPECT_TRUE(this->tf().empty());
    this->stepWith(10 * kSecond + 500 * kMilli, jointState(10 * kSecond + 500 * kMilli, "joint1", 0.3));
    EXPECT_EQ(this->tf().size(), 1U);
}

// A frequency below 1 Hz is 1 Hz: max(publish_freq, 1.0) of upstream.
TEST_F(RobotStatePublisherStep, ThePublishFrequencyIsAtLeastOneHertz)
{
    this->build("two_links_moving_joint.urdf", "publish_frequency = 0.1");
    this->stepWith(10 * kSecond, jointState(10 * kSecond, "joint1", 0.1));
    this->stepWith(10 * kSecond + 900 * kMilli, jointState(10 * kSecond + 900 * kMilli, "joint1", 0.2));
    EXPECT_TRUE(this->tf().empty());
    this->stepWith(11 * kSecond, jointState(11 * kSecond, "joint1", 0.3));
    EXPECT_EQ(this->tf().size(), 1U);
}

TEST_F(RobotStatePublisherStep, IgnoreTimestampPublishesEveryJointState)
{
    this->build("two_links_moving_joint.urdf", "ignore_timestamp = true");
    for (int i = 0; i < 3; ++i) {
        // the same stamp each time: without the parameter only the first would pass
        this->stepWith(10 * kSecond + i * kMilli, jointState(10 * kSecond, "joint1", 0.1 * i));
        EXPECT_EQ(this->tf().size(), 1U) << i;
    }
}

TEST_F(RobotStatePublisherStep, AJointStateWithoutAStampIsOnlyPublishedWithIgnoreTimestamp)
{
    this->build("two_links_moving_joint.urdf");
    this->stepWith(10 * kSecond, jointState(0, "joint1", 0.1));  // stamp 0 < 0 + 20 ms
    EXPECT_TRUE(this->tf().empty());
}

// A joint state that moves backwards in time (a bag played again) is published again.
TEST_F(RobotStatePublisherStep, MovingBackwardsInTimeRepublishesTheJointTransforms)
{
    this->build("two_links_moving_joint.urdf");
    this->stepWith(100 * kSecond, jointState(100 * kSecond, "joint1", 0.1));
    ASSERT_EQ(this->tf().size(), 1U);

    // the clock went back to 5 s: the last published stamp (100 s) would hold this one back
    this->stepWith(5 * kSecond, jointState(5 * kSecond, "joint1", 0.2));
    ASSERT_EQ(this->tf().size(), 1U);
    EXPECT_EQ(this->tf()[0].transforms[0].header.stamp.secs, 5U);
}

// Each joint is throttled by itself: the joint seen least recently decides.
TEST_F(RobotStatePublisherStep, ANewJointInAJointStateIsPublishedAtOnce)
{
    this->build("pr2.urdf");
    JointState first = jointState(10 * kSecond, "torso_lift_joint", 0.1);
    this->stepWith(10 * kSecond, first);
    ASSERT_EQ(this->tf().size(), 1U);

    // 10 ms later the known joint alone would be held back; with a joint never published the
    // least recently published is that one, last published at 0, and the whole state goes out
    JointState second = jointState(10 * kSecond + 10 * kMilli, "head_pan_joint", 0.2);
    second.name.push_back("torso_lift_joint");
    second.position.push_back(0.3);
    this->stepWith(10 * kSecond + 10 * kMilli, second);
    ASSERT_EQ(this->tf().size(), 1U);
    EXPECT_EQ(this->tf()[0].transforms.size(), 2U);
}

TEST_F(RobotStatePublisherStep, AJointStateOfNoKnownJointSendsNothing)
{
    this->build("two_links_moving_joint.urdf");
    this->stepWith(10 * kSecond, jointState(10 * kSecond, "no_such_joint", 0.1));
    EXPECT_TRUE(this->tf().empty());
}

// An invalid JointState is ignored: the name and position counts differ.
TEST_F(RobotStatePublisherStep, AJointStateWhoseNamesAndPositionsDifferIsIgnored)
{
    this->build("two_links_moving_joint.urdf");
    JointState noPosition = jointState(10 * kSecond, "joint1", 0.0);
    noPosition.position.clear();
    this->stepWith(10 * kSecond, noPosition);
    EXPECT_TRUE(this->tf().empty());

    JointState tooMany = jointState(10 * kSecond + 100 * kMilli, "joint1", 0.0);
    tooMany.position.push_back(1.0);
    this->stepWith(10 * kSecond + 100 * kMilli, tooMany);
    EXPECT_TRUE(this->tf().empty());

    // and the next valid one is published: the invalid ones changed nothing
    this->stepWith(10 * kSecond + 200 * kMilli, jointState(10 * kSecond + 200 * kMilli, "joint1", 0.0));
    EXPECT_EQ(this->tf().size(), 1U);
}

TEST_F(RobotStatePublisherStep, AMimicJointFollowsItsJoint)
{
    // elbow mimics shoulder at 2 * position + 0.5; the joint state names only the shoulder
    this->build(rsp_test::kArm);
    this->stepWith(10 * kSecond, jointState(10 * kSecond, "shoulder", 0.25));
    ASSERT_EQ(this->tf().size(), 1U);
    ASSERT_EQ(this->tf()[0].transforms.size(), 2U);
    for (const TransformStamped& transform : this->tf()[0].transforms) {
        const double angle = 2.0 * std::asin(transform.transform.rotation.y);  // about y
        if (transform.child_frame_id == "upper") {
            EXPECT_NEAR(angle, 0.25, 1e-9);
        } else {
            EXPECT_EQ(transform.child_frame_id, "lower");
            EXPECT_NEAR(angle, 2.0 * 0.25 + 0.5, 1e-9);
        }
    }
}

// A joint the state gives is not replaced by what it mimics: upstream's insert() keeps it.
TEST_F(RobotStatePublisherStep, AMimicJointThatTheJointStateGivesKeepsItsOwnPosition)
{
    this->build(rsp_test::kArm);
    JointState state = jointState(10 * kSecond, "shoulder", 0.25);
    state.name.push_back("elbow");
    state.position.push_back(-1.0);
    this->stepWith(10 * kSecond, state);
    ASSERT_EQ(this->tf().size(), 1U);
    for (const TransformStamped& transform : this->tf()[0].transforms) {
        if (transform.child_frame_id == "lower") {
            EXPECT_NEAR(2.0 * std::asin(transform.transform.rotation.y), -1.0, 1e-9);
        }
    }
}

// use_tf_static = false: the fixed joints go out on /tf at the publish interval, 0.5 s ahead.
TEST_F(RobotStatePublisherStep, WithoutTfStaticTheFixedJointsGoOutOnTfAtEachInterval)
{
    this->build("two_links_fixed_joint.urdf", "use_tf_static = false");
    EXPECT_FALSE(this->node->usingTfStatic());

    this->stepIdle(10 * kSecond);  // anchors the timer
    EXPECT_TRUE(this->tf().empty());
    EXPECT_TRUE(this->tfStatic().empty());

    this->stepIdle(10 * kSecond + 10 * kMilli);  // not yet
    EXPECT_TRUE(this->tf().empty());

    this->stepIdle(10 * kSecond + 20 * kMilli);
    ASSERT_EQ(this->tf().size(), 1U);
    ASSERT_EQ(this->tf()[0].transforms.size(), 1U);
    EXPECT_EQ(this->tf()[0].transforms[0].child_frame_id, "link2");
    // stamped 0.5 s after the step
    EXPECT_EQ(this->tf()[0].transforms[0].header.stamp.secs, 10U);
    EXPECT_EQ(this->tf()[0].transforms[0].header.stamp.nsecs, 520U * 1'000'000U);

    this->stepIdle(10 * kSecond + 40 * kMilli);
    EXPECT_EQ(this->tf().size(), 1U);
    EXPECT_TRUE(this->tfStatic().empty());
}

// The fixed and the moving joints of one step are two messages on /tf.
TEST_F(RobotStatePublisherStep, WithoutTfStaticAStepMaySendTheFixedAndTheMovingJoints)
{
    this->build("pr2.urdf", "use_tf_static = false");
    this->stepIdle(10 * kSecond);
    this->stepWith(10 * kSecond + 20 * kMilli, jointState(10 * kSecond + 20 * kMilli, "torso_lift_joint", 0.1));
    ASSERT_EQ(this->tf().size(), 2U);
    EXPECT_GT(this->tf()[0].transforms.size(), 1U);  // the fixed joints of the PR2
    EXPECT_EQ(this->tf()[1].transforms.size(), 1U);  // torso_lift_joint
}

// frames_and_slashes: tf_prefix is on the static and the dynamic transforms.
TEST_F(RobotStatePublisherStep, TheTfPrefixIsOnEveryFrame)
{
    this->build("two_links_moving_joint.urdf", "tf_prefix = \"/robot1\"");
    this->stepWith(10 * kSecond, jointState(10 * kSecond, "joint1", 0.1));
    ASSERT_EQ(this->tf().size(), 1U);
    EXPECT_EQ(this->tf()[0].transforms[0].header.frame_id, "robot1/link1");
    EXPECT_EQ(this->tf()[0].transforms[0].child_frame_id, "robot1/link2");

    this->build("two_links_fixed_joint.urdf", "tf_prefix = \"robot1\"");
    this->stepIdle(10 * kSecond);
    ASSERT_EQ(this->tfStatic().size(), 1U);
    EXPECT_EQ(this->tfStatic()[0].transforms[0].header.frame_id, "robot1/link1");
    EXPECT_EQ(this->tfStatic()[0].transforms[0].child_frame_id, "robot1/link2");
}

// A parameter file that cannot give a robot is refused at construction, not later.
TEST_F(RobotStatePublisherStep, ARobotThatIsNoUrdfIsRefused)
{
    EXPECT_THROW(this->build("no_such_file.urdf"), hypha::ConfigError);
    EXPECT_THROW(this->build("parameter_file.h"), hypha::ConfigError);
}

// The parameter file of config/ is the one a deployment starts from: it must give a node.
TEST_F(RobotStatePublisherStep, TheShippedParameterFileGivesAPublisher)
{
    this->clear();
    this->configuration = std::make_unique<hypha::ConfigContext>(RSP_SHIPPED_CONFIG);
    EXPECT_NO_THROW(this->node = std::make_unique<JointStateListener>());
}

TEST_F(RobotStatePublisherStep, AParameterOutOfItsRangeIsRefused)
{
    EXPECT_THROW(this->build("one_link.urdf", "listener_queue_size = 0"), hypha::ConfigError);
    EXPECT_THROW(this->build("one_link.urdf", "publish_frequency = \"fast\""), hypha::ConfigError);
}

namespace {

/// What a tf listener sees: a cycle with a Transforms port, stepped on the transforms the
/// node sent. The lookups are made in its step, as a cycle makes them.
class Listener final : public hypha::CycleNode
{
  public:
    using Answer = std::expected<TransformStamped, hypha::TransformError>;

    hypha::Transforms tf{*this};

    hypha::State step(const hypha::CycleTime&) override
    {
        this->answers.clear();
        for (const auto& [target, source] : this->asks) {
            this->answers.push_back(this->tf.lookupLatest(target, source));
        }
        return hypha::ready();
    }

    std::vector<std::pair<std::string, std::string>> asks;
    std::vector<Answer>                              answers;
};

}  // namespace

// test_joint_states_bag: the PR2 at the end of upstream's bag, listened to as tf2 listened.
// The values are the ones upstream's test expects, and its EPS.
TEST_F(RobotStatePublisherStep, ThePr2OfUpstreamsBagIsConnectedAsUpstreamExpects)
{
    this->build("pr2.urdf");
    const JointState state = pr2_fixture::lastJointState();
    const int64_t    stamp = static_cast<int64_t>(state.header.stamp.secs) * kSecond
                          + static_cast<int64_t>(state.header.stamp.nsecs);

    this->stepIdle(stamp - 100 * kMilli);
    ASSERT_EQ(this->tfStatic().size(), 1U);
    const std::vector<TransformStamped> fixed = this->tfStatic()[0].transforms;
    this->stepWith(stamp, state);
    ASSERT_EQ(this->tf().size(), 1U);
    const std::vector<TransformStamped> moving = this->tf()[0].transforms;

    Listener listener;
    listener.asks = {
        {"base_link", "torso_lift_link"},
        {"base_link", "r_gripper_palm_link"},
        {"l_gripper_palm_link", "r_gripper_palm_link"},
        {"l_gripper_palm_link", "fl_caster_r_wheel_link"},
        {"base_link", "wim_link"},
    };
    hypha::testing::StepHarness listening{listener};
    hypha::testing::deliverStatic(listening, listener.tf, fixed);
    hypha::testing::deliver(listening, listener.tf, moving);
    listening.step(listener, stepAt(stamp));
    ASSERT_EQ(listener.answers.size(), listener.asks.size());

    EXPECT_TRUE(listener.answers[0].has_value());
    ASSERT_TRUE(listener.answers[1].has_value());
    EXPECT_NEAR(listener.answers[1]->transform.translation.x, 0.769198, kEps);
    EXPECT_NEAR(listener.answers[1]->transform.translation.y, -0.188800, kEps);
    EXPECT_NEAR(listener.answers[1]->transform.translation.z, 0.764914, kEps);
    ASSERT_TRUE(listener.answers[2].has_value());
    EXPECT_NEAR(listener.answers[2]->transform.translation.x, 0.000384222, kEps);
    EXPECT_NEAR(listener.answers[2]->transform.translation.y, -0.376021, kEps);
    EXPECT_NEAR(listener.answers[2]->transform.translation.z, -1.0858e-05, kEps);
    EXPECT_TRUE(listener.answers[3].has_value());
    ASSERT_FALSE(listener.answers[4].has_value());
    EXPECT_EQ(listener.answers[4].error(), hypha::TransformError::UnknownFrame);
}
