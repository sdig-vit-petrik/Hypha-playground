// The steps of the simulator with the parameter file it ships: what goes out when, that a run repeats to the bit, and that the scene is one a
// vehicle can drive through.

#include "rig.h"

#include <hypha/message_size.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <vector>

namespace {

using soak_simulator::Box;
using soak_simulator::LidarPoint;
using soak_simulator::Scene;

constexpr int64_t kLap = 90 * kSecond;
constexpr int64_t kDelay = 170 * kMilli;  // of the cloud

std::vector<LidarPoint> pointsOf(const sensor_msgs::PointCloud2& cloud)
{
    std::vector<LidarPoint> points(cloud.width);
    EXPECT_EQ(cloud.data.size(), points.size() * sizeof(LidarPoint));
    std::memcpy(points.data(), cloud.data.data(), std::min(cloud.data.size(), points.size() * sizeof(LidarPoint)));
    return points;
}

/// Every byte the steps at @p elapsed sent.
std::vector<std::vector<uint8_t>> bytesOf(Rig& rig, const std::vector<int64_t>& elapsed, int64_t start = kStart)
{
    std::vector<std::vector<uint8_t>> bytes;
    const auto                        add = [&](const auto& port) {
        for (const auto& message : rig.harness.sent(port)) {
            bytes.push_back(hypha::codec::encode(message));
        }
    };
    for (const int64_t t : elapsed) {
        rig.step(t, start);
        add(rig.node.tf_static);
        add(rig.node.autoware_orientation);
        add(rig.node.fix);
        add(rig.node.twist);
        add(rig.node.imu);
        add(rig.node.truth_odometry);
        add(rig.node.cloud);
        add(rig.node.truth_objects);
    }
    return bytes;
}

/// The shipped file with the first @p from replaced by @p to.
std::string changed(const std::string& name, const std::string& from, const std::string& to)
{
    std::ifstream     shipped(SOAK_SIMULATOR_CONFIG);
    std::stringstream text;
    text << shipped.rdbuf();
    std::string content = text.str();
    const auto  at = content.find(from);
    EXPECT_NE(at, std::string::npos) << from;
    content.replace(at, from.size(), to);
    const auto path = std::filesystem::path(SOAK_SIMULATOR_TEST_DIR) / (name + ".toml");
    std::ofstream(path) << content;
    return path.string();
}

/// True when two boxes on the ground, each made @p margin larger on every side, share a place.
bool touch(const Box& a, const Box& b, double margin)
{
    for (const double heading : {a.heading, a.heading + M_PI_2, b.heading, b.heading + M_PI_2}) {
        const auto half = [&](const Box& box) {
            return std::abs(std::cos(box.heading - heading)) * (box.length / 2.0 + margin) +
                   std::abs(std::sin(box.heading - heading)) * (box.width / 2.0 + margin);
        };
        const double apart = (b.x - a.x) * std::cos(heading) + (b.y - a.y) * std::sin(heading);
        if (std::abs(apart) > half(a) + half(b)) {
            return false;
        }
    }
    return true;
}

}  // namespace

TEST(SoakSimulator, TheRatesAreTheOnesOfTheFileOnALateHostToo)
{
    Rig rig;
    for (int64_t i = 0; i < 300; ++i) {
        rig.step(i * 10 * kMilli + (i * 7919) % (3 * kMilli));  // each step up to 3 ms late
    }
    EXPECT_EQ(rig.harness.allSent(rig.node.tf_static).size(), 1U);
    EXPECT_EQ(rig.harness.allSent(rig.node.fix).size(), 300U);
    EXPECT_EQ(rig.harness.allSent(rig.node.autoware_orientation).size(), 300U);
    EXPECT_EQ(rig.harness.allSent(rig.node.twist).size(), 300U);
    EXPECT_EQ(rig.harness.allSent(rig.node.imu).size(), 300U);
    EXPECT_EQ(rig.harness.allSent(rig.node.truth_odometry).size(), 300U);
    EXPECT_EQ(rig.harness.allSent(rig.node.truth_objects).size(), 30U);
    const auto clouds = rig.harness.allSent(rig.node.cloud);
    ASSERT_EQ(clouds.size(), 30U);
    for (size_t i = 0; i < clouds.size(); ++i) {
        const int64_t elapsed = clouds[i].step.nanos() - kStart;
        EXPECT_EQ((elapsed + 5 * kMilli) / (100 * kMilli), static_cast<int64_t>(i));
        EXPECT_LT(elapsed % (100 * kMilli), 3 * kMilli);
    }
}

TEST(SoakSimulator, ALateStepLosesItsSamplesAndNoMore)
{
    Rig rig;
    rig.step(0);
    ASSERT_EQ(rig.harness.sent(rig.node.cloud).size(), 1U);
    rig.step(370 * kMilli);  // three clouds were due
    EXPECT_EQ(rig.harness.sent(rig.node.cloud).size(), 1U);
    EXPECT_EQ(rig.harness.sent(rig.node.fix).size(), 1U);
    const auto late = rig.harness.sent(rig.node.truth_odometry);
    rig.step(380 * kMilli);
    EXPECT_EQ(rig.harness.sent(rig.node.cloud).size(), 0U);
    rig.step(400 * kMilli);
    EXPECT_EQ(rig.harness.sent(rig.node.cloud).size(), 1U);
    const auto after = rig.harness.sent(rig.node.truth_odometry);

    // the same steps with none late
    Rig steady;
    for (int64_t t = 0; t <= 400; t += 10) {
        steady.step(t * kMilli);
    }
    EXPECT_EQ(hypha::codec::encode(late[0].pose), hypha::codec::encode(steady.harness.allSent(steady.node.truth_odometry)[37].message.pose));
    EXPECT_EQ(hypha::codec::encode(after[0].pose), hypha::codec::encode(steady.harness.allSent(steady.node.truth_odometry)[40].message.pose));
}

TEST(SoakSimulator, AClockThatIsSetBackMovesTheVehicleToWhereItWas)
{
    Rig rig;
    rig.step(0);
    rig.step(kSecond);
    const auto there = rig.harness.sent(rig.node.truth_odometry)[0];
    rig.step(20 * kSecond);
    rig.step(kSecond);
    EXPECT_EQ(hypha::codec::encode(rig.harness.sent(rig.node.truth_odometry)[0].pose), hypha::codec::encode(there.pose));
    EXPECT_EQ(rig.harness.sent(rig.node.cloud).size(), 1U);
    rig.step(-kSecond);  // before the start: at the end of the lap before
    const auto before = rig.harness.sent(rig.node.truth_odometry)[0];
    rig.step(kLap - kSecond);
    EXPECT_EQ(hypha::codec::encode(rig.harness.sent(rig.node.truth_odometry)[0].pose), hypha::codec::encode(before.pose));
    EXPECT_EQ(rig.harness.allSent(rig.node.tf_static).size(), 1U);
}

TEST(SoakSimulator, TwoRunsWithOneSeedAreTheSameToTheBit)
{
    const std::vector<int64_t> elapsed{0, 10 * kMilli, 100 * kMilli, 47 * kSecond, kLap, 7 * 86'400 * kSecond};
    std::vector<std::vector<uint8_t>> first;
    {
        Rig rig;
        first = bytesOf(rig, elapsed);
    }
    ASSERT_GT(first.size(), elapsed.size() * 5);
    {
        Rig rig;
        EXPECT_EQ(bytesOf(rig, elapsed), first);
    }
    Rig other(changed("seed", "seed = 20261222", "seed = 20261223"));
    EXPECT_NE(bytesOf(other, elapsed), first);
}

TEST(SoakSimulator, TheTruthOf30DaysLaterIsTheOneOfTheFirstLap)
{
    constexpr int64_t kLaps = 30 * 86'400 * kSecond / kLap;
    Rig               rig;  // the first step is the one at 0
    for (int64_t t = 0; t < kLap; t += 4 * kSecond + 700 * kMilli) {
        std::vector<std::vector<uint8_t>> truth[3];
        const int64_t                     later[3] = {t, t + kLap, t + kLaps * kLap};
        std::vector<uint64_t>             points;
        for (size_t i = 0; i < 3; ++i) {
            rig.step(later[i]);
            const auto odometry = rig.harness.sent(rig.node.truth_odometry)[0];
            truth[i].push_back(hypha::codec::encode(odometry.pose));
            truth[i].push_back(hypha::codec::encode(odometry.twist));
            for (const auto& object : rig.harness.sent(rig.node.truth_objects)[0].objects) {
                truth[i].push_back(hypha::codec::encode(object));
            }
            ASSERT_EQ(rig.harness.sent(rig.node.cloud).size(), 1U);
            points.push_back(rig.harness.sent(rig.node.cloud)[0].width);
        }
        EXPECT_EQ(truth[1], truth[0]) << "at " << t;
        EXPECT_EQ(truth[2], truth[0]) << "at " << t;
        // the scene is the same, and only the noise of the points is not
        EXPECT_EQ(points[1], points[0]);
        EXPECT_EQ(points[2], points[0]);
    }
}

TEST(SoakSimulator, TheMessagesHaveTheirStampsAndTheirFrames)
{
    Rig rig;
    rig.step(0);
    const auto check = [&](const auto& port, const std::string& frame, int64_t delay = 0) {
        const auto  stamp = hypha::toRosTime(hypha::Time::fromNanos(kStart - delay));
        const auto& sent = rig.harness.sent(port);
        ASSERT_EQ(sent.size(), 1U);
        EXPECT_EQ(sent[0].header.frame_id, frame);
        EXPECT_EQ(sent[0].header.stamp.secs, stamp.secs);
        EXPECT_EQ(sent[0].header.stamp.nsecs, stamp.nsecs);
    };
    check(rig.node.autoware_orientation, "gnss_ins_link");
    check(rig.node.fix, "gnss_ins_link");
    check(rig.node.twist, "base_link");
    check(rig.node.imu, "base_link");
    check(rig.node.truth_odometry, "map");
    check(rig.node.cloud, "base_link", kDelay);
    check(rig.node.truth_objects, "map", kDelay);
    EXPECT_EQ(rig.harness.sent(rig.node.truth_odometry)[0].child_frame_id, "base_link");
    const auto tree = rig.harness.sent(rig.node.tf_static);
    ASSERT_EQ(tree.size(), 1U);
    ASSERT_EQ(tree[0].transforms.size(), 1U);
    EXPECT_EQ(tree[0].transforms[0].header.frame_id, "base_link");
    EXPECT_EQ(tree[0].transforms[0].child_frame_id, "gnss_ins_link");
}

TEST(SoakSimulator, TheTwistAndTheImuAreTheTruthWithinTheirNoise)
{
    Rig rig;
    for (int64_t t = 0; t < kLap; t += 1'370 * kMilli) {
        rig.step(t);
        const auto   truth = rig.harness.sent(rig.node.truth_odometry)[0].twist.twist;
        const auto   twist = rig.harness.sent(rig.node.twist)[0].twist;
        const auto   imu = rig.harness.sent(rig.node.imu)[0];
        const auto   motion = rig.node.scene().ego(t);
        const double bound = soak_simulator::Noise::BOUND;
        EXPECT_NEAR(twist.twist.linear.x, truth.linear.x, bound * std::sqrt(twist.covariance[0]));
        EXPECT_NEAR(twist.twist.angular.z, truth.angular.z, bound * std::sqrt(twist.covariance[35]));
        EXPECT_NEAR(imu.angular_velocity.z, truth.angular.z, bound * std::sqrt(imu.angular_velocity_covariance[8]));
        EXPECT_NEAR(imu.linear_acceleration.x, motion.acceleration, bound * std::sqrt(imu.linear_acceleration_covariance[0]));
        // towards the inside of the bend: v^2 / r
        EXPECT_NEAR(imu.linear_acceleration.y, motion.speed * motion.yaw_rate, bound * std::sqrt(imu.linear_acceleration_covariance[4]));
        const auto& q = imu.orientation;
        EXPECT_NEAR(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w, 1.0, 1e-12);
    }
}

TEST(SoakSimulator, TheTrueObjectsAreTheThingsThatTheCloudShows)
{
    Rig rig;
    std::map<std::array<uint8_t, 16>, size_t> seen;  // the thing of each id
    size_t                                    hidden = 0;
    for (int64_t t = 0; t < 2 * kLap; t += 2'300 * kMilli) {
        rig.step(t);
        ASSERT_EQ(rig.harness.sent(rig.node.cloud).size(), 1U);
        const auto points = pointsOf(rig.harness.sent(rig.node.cloud)[0]);
        const auto objects = rig.harness.sent(rig.node.truth_objects)[0].objects;
        const auto seen_at = t - kDelay;
        const auto ego = rig.node.scene().ego(seen_at);

        // the points of the cloud on each thing, in the axes of the thing
        std::vector<size_t> on(rig.node.scene().things().size());
        for (const LidarPoint& point : points) {
            if (point.intensity == soak_simulator::Lidar::GROUND_INTENSITY) {
                continue;
            }
            const double x = ego.x + std::cos(ego.heading) * point.x - std::sin(ego.heading) * point.y;
            const double y = ego.y + std::sin(ego.heading) * point.x + std::cos(ego.heading) * point.y;
            size_t       owners = 0;
            for (size_t i = 0; i < on.size(); ++i) {
                const auto&  thing = rig.node.scene().things()[i];
                const auto   motion = rig.node.scene().motion(i, seen_at);
                const double along = std::cos(motion.heading) * (x - motion.x) + std::sin(motion.heading) * (y - motion.y);
                const double beside = std::cos(motion.heading) * (y - motion.y) - std::sin(motion.heading) * (x - motion.x);
                if (std::abs(along) < thing.length / 2.0 + 0.1 && std::abs(beside) < thing.width / 2.0 + 0.1 &&
                    point.z < thing.height + 0.1) {
                    ++on[i];
                    ++owners;
                    EXPECT_EQ(point.intensity, thing.vehicle ? Scene::VEHICLE_INTENSITY : Scene::FIXTURE_INTENSITY);
                }
            }
            ASSERT_EQ(owners, 1U) << point.x << ", " << point.y << ", " << point.z << " at " << t;
        }

        size_t next = 0;
        for (size_t i = 0; i < on.size(); ++i) {
            if (on[i] < 10) {
                ++hidden;
                continue;
            }
            ASSERT_LT(next, objects.size());
            const auto& object = objects[next++];
            const auto  motion = rig.node.scene().motion(i, seen_at);
            EXPECT_EQ(object.kinematics.pose_with_covariance.pose.position.x, motion.x);
            EXPECT_EQ(object.kinematics.pose_with_covariance.pose.position.y, motion.y);
            EXPECT_EQ(object.shape.dimensions.x, rig.node.scene().things()[i].length);
            ASSERT_EQ(object.classification.size(), 1U);
            EXPECT_EQ(object.classification[0].label, rig.node.scene().things()[i].vehicle ? 1 : 0);  // CAR or UNKNOWN
            std::array<uint8_t, 16> id{};
            std::copy(object.object_id.uuid.begin(), object.object_id.uuid.end(), id.begin());
            EXPECT_EQ(seen.try_emplace(id, i).first->second, i);
        }
        EXPECT_EQ(next, objects.size());
    }
    EXPECT_EQ(seen.size(), rig.node.scene().things().size());  // each is seen at some time, under one id
    EXPECT_GT(hidden, 0U);
}

TEST(SoakSimulator, TheRoadIsClearForEveryVehicle)
{
    Rig              rig;
    const Scene&     scene = rig.node.scene();
    std::vector<Box> boxes;
    for (int64_t t = 0; t < kLap; t += 50 * kMilli) {
        scene.boxes(t, boxes);
        // the last is the ego vehicle: the box that the crop box filter cuts out of the cloud
        boxes.push_back({0.0, 0.0, 0.0, 6.0, 3.0, 2.0, 0});
        for (size_t a = 0; a < boxes.size(); ++a) {
            for (size_t b = a + 1; b < boxes.size(); ++b) {
                ASSERT_FALSE(touch(boxes[a], boxes[b], 0.2)) << a << " and " << b << " at " << t;
            }
        }
    }
}

TEST(SoakSimulator, WhatMakesNoDriveIsRefusedAtTheStart)
{
    const auto refused = [](const std::string& name, const std::string& from, const std::string& to) {
        const std::string file = changed(name, from, to);
        EXPECT_THROW(Rig{file}, hypha::ConfigError) << from << " -> " << to;
    };
    refused("lidar_rate", "lidar_hz = 10.0", "lidar_hz = 200.0");
    refused("lap", "lap_s = 90.0", "lap_s = 0.0");
    refused("line", "x_cos = [80.0, 8.0, 0.0, 8.0]", "x_cos = []");
    refused("lane", "offset = 4.0", "offset = 60.0");
    refused("size", "length = 4.4", "length = 0.0");
    refused("lidar", "azimuth_steps = 1440", "azimuth_steps = 0");
    refused("missing", "position_stddev = 0.02", "");
}
