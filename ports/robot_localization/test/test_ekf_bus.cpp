// RosEkf on the bus: the node runs in this process on the parameter file of the test, with its
// publishers and subscribers in the same process, on the host clock. These tests check what a step
// cannot: the transforms of the sensor frames and of the world frame through /tf and /tf_static, the
// outputs the harness leaves disabled (tf, accel_filtered), and the rate of the output.

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>
#include <hypha/message_stamp.h>
#include <hypha/tf/broadcaster.h>
#include <hypha/tf/transform_buffer.h>

#include "robot_localization/ros_filter.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace {

using namespace hypha::literals;
using RobotLocalization::RosEkf;
using std::chrono::milliseconds;
using std::chrono::steady_clock;

/// Messages received on a topic, in order.
template <typename M>
struct Collect
{
    std::vector<M>* received;

    void operator()(const typename hypha::testing::Subscriber<M>::ConstPtr& message) const
    {
        this->received->push_back(*message);
    }
};

/// A parameter file that includes the test's own and adds @p lines.
class ParameterFile
{
  public:
    explicit ParameterFile(const std::string& lines)
        : path_(std::filesystem::path(::testing::TempDir())
                / (std::string("ekf_bus_") + ::testing::UnitTest::GetInstance()->current_test_info()->name() + ".toml"))
    {
        std::ofstream file(this->path_);
        file << "include = [\"" << EKF_TEST_CONFIG << "\"]\n" << lines;
    }

    ~ParameterFile()
    {
        std::filesystem::remove(this->path_);
    }

    std::string path() const
    {
        return this->path_.string();
    }

  private:
    std::filesystem::path path_;
};

hypha_msgs::RosTime now()
{
    return hypha::toRosTime(hypha::now());
}

/// A publisher that sends a message at a rate, stamped when it is sent.
template <typename M>
class Periodic
{
  public:
    Periodic(hypha::testing::Publisher<M> publisher, M message, milliseconds period)
        : publisher_(std::move(publisher)), message_(std::move(message)), period_(period)
    {
    }

    void setMessage(M message)
    {
        this->message_ = std::move(message);
    }

    void stop()
    {
        this->period_ = milliseconds(0);
    }

    void publishIfDue(steady_clock::time_point at)
    {
        if (this->period_.count() > 0 && at >= this->due_) {
            this->message_.header.stamp = now();
            static_cast<void>(this->publisher_.publish(this->message_));
            this->due_ = at + this->period_;
        }
    }

  private:
    hypha::testing::Publisher<M>      publisher_;
    M                        message_;
    milliseconds             period_;
    steady_clock::time_point due_{};
};

geometry_msgs::TransformStamped transformOf(
    const std::string& parent, const std::string& child, double x, double yaw = 0.0)
{
    geometry_msgs::TransformStamped transform;
    transform.header.frame_id = parent;
    transform.header.stamp = now();
    transform.child_frame_id = child;
    transform.transform.translation.x = x;
    transform.transform.rotation.z = std::sin(yaw / 2);
    transform.transform.rotation.w = std::cos(yaw / 2);
    return transform;
}

class EkfBus : public ::testing::Test
{
  protected:
    /// Starts the node on the test's parameter file plus @p lines, and the peers that every test uses.
    void start(const std::string& lines = "")
    {
        this->file.emplace(lines);
        this->node.emplace("ekf_bus", this->file->path().c_str());
        this->ekf = std::make_unique<RosEkf>();
        this->ekf->setup();
        const auto started = this->ekf->start();
        ASSERT_TRUE(started.has_value()) << started.error();
        this->odometryOut.emplace(this->node->subscribe<nav_msgs::Odometry>(
            hypha::Topic{"/odometry/filtered"}, Collect<nav_msgs::Odometry>{&this->filtered}));
        this->tfOut.emplace(this->node->subscribe<tf2_msgs::TFMessage>(
            hypha::Topic{"/tf"}, Collect<tf2_msgs::TFMessage>{&this->transforms}));
    }

    void TearDown() override
    {
        this->tfOut.reset();
        this->odometryOut.reset();
        this->periodic.clear();
        this->tfSenders.clear();
        this->ekf.reset();
        this->node.reset();
        this->file.reset();
    }

    template <typename M>
    Periodic<M>& publish(const std::string& topic, M message, milliseconds period)
    {
        auto sender = std::make_shared<Periodic<M>>(
            this->node->advertise<M>(hypha::Topic{topic}), std::move(message), period);
        this->periodic.push_back([sender](steady_clock::time_point at) { sender->publishIfDue(at); });
        return *sender;
    }

    /// Sends @p transform now and every @p period, stamped when sent, on /tf.
    void broadcast(const geometry_msgs::TransformStamped& transform, milliseconds period)
    {
        auto broadcaster = std::make_shared<hypha::TransformBroadcaster>(*this->node);
        auto due = std::make_shared<steady_clock::time_point>();
        this->tfSenders.push_back([broadcaster, due, transform, period](steady_clock::time_point at) mutable {
            if (at >= *due) {
                geometry_msgs::TransformStamped stamped = transform;
                stamped.header.stamp = now();
                static_cast<void>(broadcaster->send(stamped));
                *due = at + period;
            }
        });
    }

    /// Runs the node for @p span, sending what is due.
    void run(milliseconds span)
    {
        const steady_clock::time_point end = steady_clock::now() + span;
        while (steady_clock::now() < end) {
            const steady_clock::time_point at = steady_clock::now();
            for (auto& send : this->tfSenders) {
                send(at);
            }
            for (auto& send : this->periodic) {
                send(at);
            }
            ASSERT_TRUE(this->node->runFor(1_ms).ok());
        }
    }

    std::optional<ParameterFile>                      file;
    std::optional<hypha::testing::Bus>                        node;
    std::unique_ptr<RosEkf>                           ekf;
    std::optional<hypha::testing::Subscriber<nav_msgs::Odometry>> odometryOut;
    std::optional<hypha::testing::Subscriber<tf2_msgs::TFMessage>> tfOut;
    std::vector<nav_msgs::Odometry>                   filtered;
    std::vector<tf2_msgs::TFMessage>                  transforms;
    std::vector<std::function<void(steady_clock::time_point)>> periodic;
    std::vector<std::function<void(steady_clock::time_point)>> tfSenders;
};

nav_msgs::Odometry odomAt(double x, double z)
{
    nav_msgs::Odometry odom;
    odom.pose.pose.position.x = x;
    odom.pose.pose.position.z = z;
    odom.pose.pose.orientation.w = 1;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    for (size_t ind = 0; ind < 36; ind += 7) {
        odom.pose.covariance[ind] = 1e-4;
    }
    return odom;
}

sensor_msgs::Imu imuWithYaw(const std::string& frame, double yaw)
{
    sensor_msgs::Imu imu;
    imu.header.frame_id = frame;
    imu.orientation.z = std::sin(yaw / 2);
    imu.orientation.w = std::cos(yaw / 2);
    for (size_t ind = 0; ind < 9; ind += 4) {
        imu.orientation_covariance[ind] = 1e-4;
    }
    return imu;
}

double yawOf(const geometry_msgs::Quaternion& orientation)
{
    return 2 * std::atan2(orientation.z, orientation.w);
}

}  // namespace

// Step 1 of the port: one odometry input and one IMU input give odometry/filtered on the bus, at the
// frequency of the node (30 Hz) and not at the rate of the inputs (50 Hz and 100 Hz).
TEST_F(EkfBus, AnOdometryAndAnImuInputGiveTheFilteredOdometry)
{
    this->start();
    this->publish("/odom_input0", odomAt(2.0, -1.0), milliseconds(20));
    this->publish("/imu_input0", imuWithYaw("base_link", M_PI / 4), milliseconds(10));
    this->run(milliseconds(1500));

    ASSERT_FALSE(this->filtered.empty());
    const nav_msgs::Odometry& last = this->filtered.back();
    EXPECT_NEAR(last.pose.pose.position.x, 2.0, 0.05);
    EXPECT_NEAR(last.pose.pose.position.y, 0.0, 0.05);
    EXPECT_NEAR(last.pose.pose.position.z, -1.0, 0.05);
    EXPECT_NEAR(yawOf(last.pose.pose.orientation), M_PI / 4, 0.1);
    EXPECT_EQ(last.header.frame_id, "odom");
    EXPECT_EQ(last.child_frame_id, "base_link");

    // 1.5 s at 30 Hz is 45 steps, the first of them before any input: the output is no faster
    // than the frequency and (with 50 Hz and 100 Hz in) close to it.
    EXPECT_LE(this->filtered.size(), 46U);
    EXPECT_GE(this->filtered.size(), 35U);
}

// Step 2 of the port: odom -> base_link goes out on /tf with the stamp and the pose of the state.
TEST_F(EkfBus, TheTransformOfTheStateGoesOutOnTf)
{
    this->start();
    this->publish("/odom_input0", odomAt(2.0, -1.0), milliseconds(20));
    this->run(milliseconds(500));

    ASSERT_FALSE(this->filtered.empty());
    ASSERT_FALSE(this->transforms.empty());
    const geometry_msgs::TransformStamped& transform = this->transforms.back().transforms.front();
    EXPECT_EQ(transform.header.frame_id, "odom");
    EXPECT_EQ(transform.child_frame_id, "base_link");
    EXPECT_NEAR(transform.transform.translation.x, 2.0, 0.05);
    EXPECT_NEAR(transform.transform.translation.z, -1.0, 0.05);
    EXPECT_EQ(this->transforms.size(), this->filtered.size());
}

TEST_F(EkfBus, TheInvertedTransformGoesOutWhenInvertTfIsSet)
{
    this->start("invert_tf = true\n");
    this->publish("/odom_input0", odomAt(2.0, -1.0), milliseconds(20));
    this->run(milliseconds(500));

    ASSERT_FALSE(this->transforms.empty());
    const geometry_msgs::TransformStamped& transform = this->transforms.back().transforms.front();
    EXPECT_EQ(transform.header.frame_id, "base_link");
    EXPECT_EQ(transform.child_frame_id, "odom");
    EXPECT_NEAR(transform.transform.translation.x, -2.0, 0.05);
}

TEST_F(EkfBus, TheAccelerationGoesOutWhenItsOutputHasATopic)
{
    this->start("[ports.outputs.accel_filtered]\ntopic = \"/accel/filtered\"\n");
    std::vector<geometry_msgs::AccelWithCovarianceStamped> accelerations;
    auto accelOut = this->node->subscribe<geometry_msgs::AccelWithCovarianceStamped>(
        hypha::Topic{"/accel/filtered"}, Collect<geometry_msgs::AccelWithCovarianceStamped>{&accelerations});
    this->publish("/odom_input0", odomAt(2.0, -1.0), milliseconds(20));
    this->run(milliseconds(500));

    ASSERT_FALSE(accelerations.empty());
    EXPECT_EQ(accelerations.back().header.frame_id, "base_link");
}

// Step 2 of the port, the world frame: map -> odom is the state in map composed with the odom -> base_link
// transform another node sends. The odometry input is in map.
TEST_F(EkfBus, TheMapToOdomTransformGoesOutWhenTheWorldFrameIsMap)
{
    this->start("world_frame = \"map\"\n");
    nav_msgs::Odometry odom = odomAt(5.0, 0.0);
    odom.header.frame_id = "map";
    this->publish("/odom_input0", odom, milliseconds(20));
    this->broadcast(transformOf("odom", "base_link", 1.0), milliseconds(10));
    this->run(milliseconds(800));

    ASSERT_FALSE(this->filtered.empty());
    EXPECT_EQ(this->filtered.back().header.frame_id, "map");
    const geometry_msgs::TransformStamped* mapToOdom = nullptr;
    for (const tf2_msgs::TFMessage& message : this->transforms) {
        for (const geometry_msgs::TransformStamped& transform : message.transforms) {
            if (transform.header.frame_id == "map") {
                mapToOdom = &transform;
            }
        }
    }
    ASSERT_NE(mapToOdom, nullptr);
    EXPECT_EQ(mapToOdom->child_frame_id, "odom");
    EXPECT_NEAR(mapToOdom->transform.translation.x, 4.0, 0.1);
}

// The transform rule: a measurement in a frame whose transform to base_link is not in the buffer is dropped
// (it is not held), and the next one after the transform came is fused.
TEST_F(EkfBus, AMeasurementWhoseTransformIsNotThereIsDroppedAndTheNextOneIsFused)
{
    this->start();
    this->publish("/imu_input0", imuWithYaw("imu_link", 0.5), milliseconds(10));
    this->run(milliseconds(500));
    EXPECT_TRUE(this->filtered.empty());

    // imu_link is mounted turned by pi/4 on base_link: the same IMU orientation is then pi/4 less yaw
    // of the robot. The transform is static, so every sample finds it.
    hypha::StaticTransformBroadcaster statics{*this->node};
    ASSERT_TRUE(statics.send(transformOf("base_link", "imu_link", 0.0, M_PI / 4)));
    this->run(milliseconds(800));

    ASSERT_FALSE(this->filtered.empty());
    EXPECT_NEAR(yawOf(this->filtered.back().pose.pose.orientation), 0.5 - M_PI / 4, 0.1);
}

// The silence rule: an input that stops is stale after its silence_ms, the others go on, and the filter
// predicts forward when nothing arrives (sensor_timeout) as upstream does.
TEST_F(EkfBus, AnInputThatStopsIsStaleAndTheFilterPredictsForward)
{
    this->start();
    nav_msgs::Odometry odom;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    odom.twist.twist.linear.x = 2.0;
    odom.pose.pose.orientation.w = 1;
    for (size_t ind = 0; ind < 36; ind += 7) {
        odom.twist.covariance[ind] = 1e-4;
    }
    Periodic<nav_msgs::Odometry>& sender = this->publish("/odom_input2", odom, milliseconds(20));
    this->run(milliseconds(500));
    EXPECT_EQ(this->ekf->odom_inputs[2].port.verdict(), hypha::InputVerdict::Usable);
    ASSERT_FALSE(this->filtered.empty());

    sender.stop();
    this->filtered.clear();
    this->run(milliseconds(600));
    EXPECT_EQ(this->ekf->odom_inputs[2].port.verdict(), hypha::InputVerdict::Stale);
    ASSERT_GE(this->filtered.size(), 2U);
    EXPECT_GT(this->filtered.back().pose.pose.position.x, this->filtered.front().pose.pose.position.x + 0.5);
}

TEST_F(EkfBus, WithNoInputNothingIsSentAndEveryInputNeverArrived)
{
    this->start();
    this->run(milliseconds(500));
    EXPECT_TRUE(this->filtered.empty());
    EXPECT_TRUE(this->transforms.empty());
    EXPECT_EQ(this->ekf->odom_inputs[0].port.verdict(), hypha::InputVerdict::NeverArrived);
    EXPECT_EQ(this->ekf->imu_inputs[0].port.verdict(), hypha::InputVerdict::NeverArrived);
    EXPECT_EQ(this->ekf->pose_inputs[0].port.verdict(), hypha::InputVerdict::NeverArrived);
    EXPECT_EQ(this->ekf->twist_inputs[0].port.verdict(), hypha::InputVerdict::NeverArrived);
}

TEST_F(EkfBus, SetPoseOnTheBusMovesTheState)
{
    this->start();
    this->publish("/odom_input0", odomAt(2.0, -1.0), milliseconds(20));
    this->run(milliseconds(300));
    ASSERT_FALSE(this->filtered.empty());

    auto setPose = this->node->advertise<geometry_msgs::PoseWithCovarianceStamped>(hypha::Topic{"/set_pose"});
    geometry_msgs::PoseWithCovarianceStamped pose;
    pose.header.frame_id = "odom";
    pose.pose.pose.position.x = 40.0;
    pose.pose.pose.position.y = 30.0;
    pose.pose.pose.orientation.w = 1;
    for (size_t ind = 0; ind < 36; ind += 7) {
        pose.pose.covariance[ind] = 1e-6;
    }
    this->periodic.clear();
    this->run(milliseconds(100));
    pose.header.stamp = now();
    ASSERT_TRUE(setPose.publish(pose));
    this->filtered.clear();
    this->run(milliseconds(300));

    ASSERT_FALSE(this->filtered.empty());
    EXPECT_NEAR(this->filtered.back().pose.pose.position.x, 40.0, 0.5);
    EXPECT_NEAR(this->filtered.back().pose.pose.position.y, 30.0, 0.5);
}
