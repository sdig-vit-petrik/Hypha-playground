// robot_state_publisher on the bus: the node runs in this process, on host time, with a
// parameter file of this test; a publisher sends /joint_states and subscribers read /tf and
// /tf_static. What upstream's launch files did with rostest and a tf2 listener.

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>

#include "parameter_file.h"
#include "robot_state_publisher/joint_state_listener.h"

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace {

using namespace hypha::literals;
using robot_state_publisher::JointStateListener;
using sensor_msgs::JointState;
using std::chrono::milliseconds;
using std::chrono::steady_clock;
using tf2_msgs::TFMessage;

struct Collect
{
    std::vector<TFMessage>* received;

    void operator()(const hypha::testing::Subscriber<TFMessage>::ConstPtr& message) const
    {
        this->received->push_back(*message);
    }
};

class RobotStatePublisherBus : public ::testing::Test
{
  protected:
    void start(const std::string& urdf, const std::string& parameters = "")
    {
        this->parameters = std::make_unique<rsp_test::ParameterFile>(urdf, parameters);
        this->node.emplace("robot_state_publisher_bus", this->parameters->path());
        this->listener = std::make_unique<JointStateListener>();
        const auto started = this->listener->start();
        ASSERT_TRUE(started.has_value()) << started.error();
        this->joint_states.emplace(this->node->advertise<JointState>(hypha::Topic{"/joint_states"}));
    }

    /// Subscribes to /tf and /tf_static now: a subscriber that comes late.
    void listen()
    {
        this->tf_sub.emplace(this->node->subscribe<TFMessage>(hypha::Topic{"/tf"}, Collect{&this->tf}));
        this->tf_static_sub.emplace(
            this->node->subscribe<TFMessage>(hypha::Topic{"/tf_static"}, Collect{&this->tf_static}));
    }

    void TearDown() override
    {
        this->tf_static_sub.reset();
        this->tf_sub.reset();
        this->joint_states.reset();
        this->listener.reset();
        this->node.reset();
        this->parameters.reset();
    }

    /// Runs the node for @p span.
    void run(milliseconds span)
    {
        const steady_clock::time_point end = steady_clock::now() + span;
        while (steady_clock::now() < end) {
            ASSERT_TRUE(this->node->runFor(1_ms).ok());
        }
    }

    /// Publishes a JointState of @p joint at @p position, stamped now.
    void publish(const std::string& joint, double position)
    {
        JointState state;
        state.header.stamp = hypha::toRosTime(hypha::now());
        state.name = {joint};
        state.position = {position};
        ASSERT_TRUE(this->joint_states->publish(state));
    }

    std::unique_ptr<rsp_test::ParameterFile>        parameters;
    std::optional<hypha::testing::Bus>                      node;
    std::unique_ptr<JointStateListener>             listener;
    std::optional<hypha::testing::Publisher<JointState>>     joint_states;
    std::optional<hypha::testing::Subscriber<TFMessage>>     tf_sub;
    std::optional<hypha::testing::Subscriber<TFMessage>>     tf_static_sub;
    std::vector<TFMessage>                          tf;
    std::vector<TFMessage>                          tf_static;
};

}  // namespace

// The upstream test_two_links_fixed_joint on the bus: /tf_static is latched, so a listener that
// comes after the node has published it still gets the fixed joint.
TEST_F(RobotStatePublisherBus, ALateListenerGetsTheLatchedFixedJoint)
{
    this->start("two_links_fixed_joint.urdf");
    this->run(milliseconds(300));  // the node has stepped, without a joint state
    this->listen();
    this->run(milliseconds(300));
    ASSERT_EQ(this->tf_static.size(), 1U);
    ASSERT_EQ(this->tf_static[0].transforms.size(), 1U);
    EXPECT_EQ(this->tf_static[0].transforms[0].header.frame_id, "link1");
    EXPECT_EQ(this->tf_static[0].transforms[0].child_frame_id, "link2");
    EXPECT_NEAR(this->tf_static[0].transforms[0].transform.translation.x, 5.0, 0.01);
    EXPECT_TRUE(this->tf.empty());
}

// The upstream test_two_links_moving_joint on the bus: the joint state at 10 Hz for a second
// is a transform each, and none of them is static.
TEST_F(RobotStatePublisherBus, AMovingJointFollowsTheJointStates)
{
    this->start("two_links_moving_joint.urdf");
    this->listen();
    for (int i = 0; i < 10; ++i) {
        this->publish("joint1", M_PI);
        this->run(milliseconds(100));
    }
    ASSERT_GE(this->tf.size(), 8U);
    for (const TFMessage& message : this->tf) {
        ASSERT_EQ(message.transforms.size(), 1U);
        EXPECT_EQ(message.transforms[0].header.frame_id, "link1");
        EXPECT_EQ(message.transforms[0].child_frame_id, "link2");
        EXPECT_NEAR(message.transforms[0].transform.translation.x, 5.0, 0.01);
        EXPECT_NEAR(message.transforms[0].transform.translation.y, 0.0, 0.01);
        EXPECT_NEAR(message.transforms[0].transform.translation.z, 0.0, 0.01);
    }
    EXPECT_TRUE(this->tf_static.empty());
}

// The node publishes what it was given, at the rate of publish_frequency: 100 Hz of joint
// states are 20 Hz of transforms at publish_frequency = 20.
TEST_F(RobotStatePublisherBus, TheTransformsAreThrottledToThePublishFrequency)
{
    this->start("two_links_moving_joint.urdf", "publish_frequency = 20.0");
    this->listen();
    const steady_clock::time_point end = steady_clock::now() + milliseconds(1000);
    while (steady_clock::now() < end) {
        this->publish("joint1", 0.5);
        this->run(milliseconds(10));
    }
    EXPECT_GE(this->tf.size(), 12U);
    EXPECT_LE(this->tf.size(), 22U);
}
