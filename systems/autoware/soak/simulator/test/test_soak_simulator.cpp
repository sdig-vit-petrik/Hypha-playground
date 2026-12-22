// The steps of the simulator with the parameter files it ships: what goes out when, that a run repeats to the bit, and that the scenes are ones a
// vehicle can drive through.

#include "rig.h"

#include "soak_simulator/city.h"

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
using soak_simulator::Kind;
using soak_simulator::LidarPoint;
using soak_simulator::Scene;

constexpr int64_t kLap = 90 * kSecond;  // of the open road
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

/// A shipped file, after how long its scene repeats, and how close its things come to each other.
struct Shipped
{
    const char* name;
    const char* file;
    int64_t     period_ns;
    double      margin;  ///< [m], round each of two things
};

class BothScenes : public testing::TestWithParam<Shipped>
{
};

INSTANTIATE_TEST_SUITE_P(SoakSimulator, BothScenes,
                         testing::Values(Shipped{"OpenRoad", SOAK_SIMULATOR_CONFIG, kLap, 0.2}, Shipped{"City", SOAK_SIMULATOR_CITY, 600 * kSecond, 0.1}),
                         [](const auto& info) { return std::string(info.param.name); });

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

TEST_P(BothScenes, TheTruthOf30DaysLaterIsTheOneOfTheFirstPeriod)
{
    const int64_t period = GetParam().period_ns;
    const int64_t periods = 30 * 86'400 * kSecond / period;
    Rig           rig(GetParam().file);  // the first step is the one at 0
    for (int64_t t = 0; t < period; t += period / 25 + 700 * kMilli) {
        std::vector<std::vector<uint8_t>> truth[3];
        const int64_t                     later[3] = {t, t + period, t + periods * period};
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

TEST_P(BothScenes, TheTwistAndTheImuAreTheTruthWithinTheirNoise)
{
    Rig rig(GetParam().file);
    for (int64_t t = 0; t < kLap; t += 1'370 * kMilli) {
        rig.step(t);
        const auto   truth = rig.harness.sent(rig.node.truth_odometry)[0].twist.twist;
        const auto   twist = rig.harness.sent(rig.node.twist)[0].twist;
        const auto   imu = rig.harness.sent(rig.node.imu)[0];
        const auto   motion = rig.node.scene().ego(t);
        const auto   attitude = rig.node.scene().terrain().attitude(motion);
        const double weight = 9.80665;
        const double bound = soak_simulator::Noise::BOUND;
        EXPECT_NEAR(twist.twist.linear.x, truth.linear.x, bound * std::sqrt(twist.covariance[0]));
        EXPECT_NEAR(twist.twist.angular.z, truth.angular.z, bound * std::sqrt(twist.covariance[35]));
        EXPECT_NEAR(imu.angular_velocity.z, truth.angular.z, bound * std::sqrt(imu.angular_velocity_covariance[8]));
        // uphill the weight pushes it back into the seat too
        EXPECT_NEAR(imu.linear_acceleration.x, motion.acceleration - weight * std::sin(attitude.pitch), bound * std::sqrt(imu.linear_acceleration_covariance[0]));
        // towards the inside of the bend: v^2 / r
        EXPECT_NEAR(imu.linear_acceleration.y, motion.speed * motion.yaw_rate + weight * std::sin(attitude.roll) * std::cos(attitude.pitch),
                    bound * std::sqrt(imu.linear_acceleration_covariance[4]));
        EXPECT_NEAR(imu.linear_acceleration.z, weight, 0.02 + bound * std::sqrt(imu.linear_acceleration_covariance[8]));
        const auto& q = imu.orientation;
        EXPECT_NEAR(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w, 1.0, 1e-12);
    }
}

TEST_P(BothScenes, TheTrueObjectsAreTheThingsThatTheCloudShows)
{
    Rig          rig(GetParam().file);
    const Scene& scene = rig.node.scene();
    size_t       hidden = 0;
    for (int64_t t = 0; t < GetParam().period_ns; t += GetParam().period_ns / 40 + 300 * kMilli) {
        rig.step(t);
        ASSERT_EQ(rig.harness.sent(rig.node.cloud).size(), 1U);
        const auto                       points = pointsOf(rig.harness.sent(rig.node.cloud)[0]);
        const auto                       objects = rig.harness.sent(rig.node.truth_objects)[0].objects;
        const auto                       seen_at = t - kDelay;
        const auto                       ego = scene.ego(seen_at);
        const soak_simulator::GroundView ground(scene.terrain(), ego);

        /// A thing in the axes of the vehicle.
        struct Place
        {
            size_t thing;
            double x, y, z, cosine, sine;
            size_t points{0}, only{0};  // on it, and on nothing else
        };
        std::vector<Place> places;
        for (size_t i = 0; i < scene.things().size(); ++i) {
            const auto at = scene.motion(i, seen_at);
            if (!at.has_value() || std::hypot(at->x - ego.x, at->y - ego.y) > 100.0) {
                continue;
            }
            const double dx = at->x - ego.x;
            const double dy = at->y - ego.y;
            const double x = std::cos(ego.heading) * dx + std::sin(ego.heading) * dy;
            const double y = std::cos(ego.heading) * dy - std::sin(ego.heading) * dx;
            places.push_back({i, x, y, ground.height(x, y), std::cos(at->heading - ego.heading), std::sin(at->heading - ego.heading)});
        }
        for (const LidarPoint& point : points) {
            if (point.intensity == soak_simulator::Lidar::GROUND_INTENSITY) {
                continue;
            }
            Place* owner = nullptr;
            size_t owners = 0;
            for (Place& place : places) {
                const auto&  thing = scene.things()[place.thing];
                const double along = place.cosine * (point.x - place.x) + place.sine * (point.y - place.y);
                const double beside = place.cosine * (point.y - place.y) - place.sine * (point.x - place.x);
                if (std::abs(along) < thing.length / 2.0 + 0.1 && std::abs(beside) < thing.width / 2.0 + 0.1 && point.z < place.z + thing.height + 0.1) {
                    ++place.points;
                    ++owners;
                    owner = &place;
                }
            }
            ASSERT_GE(owners, 1U) << point.x << ", " << point.y << ", " << point.z << " at " << t;
            owner->only += owners == 1 ? 1 : 0;
        }

        size_t next = 0;
        for (const Place& place : places) {
            const auto motion = *scene.motion(place.thing, seen_at);
            const bool sent = next < objects.size() && objects[next].kinematics.pose_with_covariance.pose.position.x == motion.x &&
                              objects[next].kinematics.pose_with_covariance.pose.position.y == motion.y;
            if (!sent) {
                EXPECT_LT(place.only, 10U) << "thing " << place.thing << " at " << t;
                ++hidden;
                continue;
            }
            const auto& object = objects[next++];
            const auto& thing = scene.things()[place.thing];
            EXPECT_GE(place.points, 10U) << "thing " << place.thing << " at " << t;
            EXPECT_EQ(object.shape.dimensions.x, thing.length);
            EXPECT_NEAR(object.kinematics.pose_with_covariance.pose.position.z, scene.terrain().height(motion.x, motion.y) + thing.height / 2.0, 1e-9);
            EXPECT_EQ(object.kinematics.is_stationary, thing.moves() ? 0 : 1);
        }
        EXPECT_EQ(next, objects.size());
    }
    EXPECT_GT(hidden, 0U);
}

TEST_P(BothScenes, EachOfTheTrafficIsSeenAtSomeTimeUnderOneIdAndItsClass)
{
    // the labels of autoware_perception_msgs/ObjectClassification
    const std::map<Kind, int> labels{{Kind::FIXTURE, 0}, {Kind::TREE, 0}, {Kind::CAR, 1}, {Kind::TRUCK, 2}, {Kind::BUS, 3}, {Kind::BICYCLE, 6}, {Kind::PEDESTRIAN, 7}};
    Rig                       rig(GetParam().file);
    const Scene&              scene = rig.node.scene();
    std::map<std::array<uint8_t, 16>, size_t> seen;  // the thing of each id
    for (int64_t t = 0; t < GetParam().period_ns; t += 700 * kMilli) {
        rig.step(t);
        size_t i = 0;
        for (const auto& object : rig.harness.sent(rig.node.truth_objects)[0].objects) {
            // they are in the order of the things
            const auto& position = object.kinematics.pose_with_covariance.pose.position;
            for (; i < scene.things().size(); ++i) {
                const auto motion = scene.motion(i, t - kDelay);
                if (motion.has_value() && motion->x == position.x && motion->y == position.y) {
                    break;
                }
            }
            ASSERT_LT(i, scene.things().size());
            ASSERT_EQ(object.classification.size(), 1U);
            EXPECT_EQ(object.classification[0].label, labels.at(scene.things()[i].kind));
            std::array<uint8_t, 16> id{};
            std::copy(object.object_id.uuid.begin(), object.object_id.uuid.end(), id.begin());
            EXPECT_EQ(seen.try_emplace(id, i).first->second, i);
        }
    }
    std::vector<bool> found(scene.things().size());
    for (const auto& [id, thing] : seen) {
        found[thing] = true;
    }
    for (size_t i = 0; i < found.size(); ++i) {
        const Kind kind = scene.things()[i].kind;
        EXPECT_TRUE(found[i] || kind == Kind::FIXTURE || kind == Kind::TREE) << "thing " << i;
    }
}

TEST_P(BothScenes, NothingTouchesAnythingElse)
{
    Rig                 rig(GetParam().file);
    const Scene&        scene = rig.node.scene();
    const auto          kind = [&](size_t owner) { return owner < scene.things().size() ? scene.things()[owner].kind : Kind::CAR; };
    const auto          moves = [&](size_t owner) { return owner >= scene.things().size() || scene.things()[owner].moves(); };
    std::vector<Box>    boxes;
    std::vector<size_t> owners;
    for (int64_t t = 0; t < GetParam().period_ns; t += 100 * kMilli) {
        scene.boxes(t, boxes, owners);
        // the last is the ego vehicle: the box that the crop box filter cuts out of the cloud
        boxes.push_back({0.0, 0.0, 0.0, 6.0, 3.0, 2.0, 0});
        owners.push_back(scene.things().size());
        for (size_t a = 0; a < boxes.size(); ++a) {
            for (size_t b = a + 1; b < boxes.size(); ++b) {
                // What stands there is looked at once, and houses may be built into each other. A crown may be above a car.
                const bool one = owners[a] == owners[b] || (kind(owners[a]) == Kind::FIXTURE && kind(owners[b]) == Kind::FIXTURE);
                if (one || (t > 0 && !moves(owners[a]) && !moves(owners[b])) || boxes[a].bottom > boxes[b].top || boxes[b].bottom > boxes[a].top) {
                    continue;
                }
                ASSERT_FALSE(soak_simulator::touch(boxes[a], boxes[b], GetParam().margin)) << owners[a] << " and " << owners[b] << " at " << t;
            }
        }
    }
}

TEST_P(BothScenes, NothingJumpsAndWhatComesAndGoesDoesItOutOfRange)
{
    Rig          rig(GetParam().file);
    const Scene& scene = rig.node.scene();
    size_t       came = 0;
    for (size_t i = 0; i < scene.things().size(); ++i) {
        if (!scene.things()[i].moves()) {
            continue;
        }
        auto before = scene.motion(i, 0);
        for (int64_t t = 100 * kMilli; t <= GetParam().period_ns; t += 100 * kMilli) {
            const auto now = scene.motion(i, t);
            if (now.has_value() && before.has_value()) {
                ASSERT_LT(std::hypot(now->x - before->x, now->y - before->y), 2.0) << "thing " << i << " at " << t;
            } else if (now.has_value() != before.has_value()) {
                const auto& there = now.has_value() ? now : before;
                const auto  ego = scene.ego(t);
                ASSERT_GT(std::hypot(there->x - ego.x, there->y - ego.y), 80.0 + scene.things()[i].length) << "thing " << i << " at " << t;
                came += now.has_value() ? 1 : 0;
            }
            before = now;
        }
    }
    EXPECT_EQ(came, GetParam().period_ns == kLap ? 0U : 24U);  // cross_traffic of city.toml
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
    refused("kind", "[[vehicles]] ", "[[vehicles]]\nkind = \"boat\" ");
}

TEST(SoakSimulator, WhatMakesNoCityIsRefused)
{
    const Rig                        rig(SOAK_SIMULATOR_CITY);
    const soak_simulator::Route&     route = rig.node.scene().route();
    soak_simulator::City::Parameters good{{1.5, 200.0, 0.14}, 80.0, 4, 0.5, 10, 1, 2, 4};
    EXPECT_NO_THROW(soak_simulator::City(route, good, {}, 1));
    auto bad = good;
    bad.period_laps = 0;
    EXPECT_THROW(soak_simulator::City(route, bad, {}, 1), std::invalid_argument);
    bad = good;
    bad.parked = 1.5;
    EXPECT_THROW(soak_simulator::City(route, bad, {}, 1), std::invalid_argument);
    // a bend too sharp for the fronts on its inside
    soak_simulator::Route::Parameters circle;
    circle.lap_ns = kLap;
    circle.x_cos = {12.0};
    circle.y_sin = {12.0};
    EXPECT_THROW(soak_simulator::City(soak_simulator::Route(circle), good, {}, 1), std::invalid_argument);
}
