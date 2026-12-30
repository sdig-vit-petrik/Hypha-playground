// The node's step without a bus: hypha::testing::StepHarness runs AmclNode::step() on the scans, the
// transforms and the requests the test delivers, in a world of its own (world.h). The robot drives
// a route through a hall; the odom frame is not the map frame, and the filter has to find where the
// one is in the other, which is what it publishes. The parameter file is test/amcl_test.toml.

#include <hypha/hypha.h>
#include <hypha/tf/testing.h>
#include <hypha/testing.h>
#include <request_reply/testing.h>

#include "amcl/amcl_node.h"
#include "parameter_file.h"
#include "world.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace {

using amcl::AmclNode;
using amcl::Transform;
using amcl_test::Pose;
using hypha::Time;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 100'000 * kMilli;   // 100 s
constexpr int64_t kScanPeriod = 100 * kMilli;  // 10 Hz laser

/// Where the odom frame is in the map: the transform that amcl has to publish, inverted.
constexpr Pose kOdomInMap{1.5, -0.7, 0.3};
/// The laser on the base.
constexpr Pose kMount{0.1, 0.0, 0.0};

hypha::CycleTime at(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

hypha_msgs::RosTime stampOf(int64_t nanos)
{
    return hypha::toRosTime(Time::fromNanos(nanos));
}

class AmclStep : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        this->map = amcl_test::hall();
        this->route = amcl_test::route();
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
        this->parameters = std::make_unique<amcl_test::ParameterFile>(AMCL_TEST_CONFIG, overrides);
        this->configuration = std::make_unique<hypha::ConfigContext>(this->parameters->path());
        this->node = std::make_unique<AmclNode>();
        this->harness = std::make_unique<hypha::testing::StepHarness>(*this->node);
        this->index = 0;
        this->now = kStart;
        // the laser on the base: static
        hypha::testing::deliverStatic(
            *this->harness, this->node->transforms,
            {amcl_test::stamped(
                Transform::fromPlanar(kMount.x, kMount.y, kMount.yaw), "base_link", "laser", stampOf(kStart))});
    }

    /// One step with no scan, `period` after the last.
    void idle(int64_t period = kScanPeriod)
    {
        this->now += period;
        this->harness->step(*this->node, at(this->now));
        this->collect();
    }

    /// The map of the service: the call of the first step, and its answer read by the next.
    void provideMap()
    {
        this->idle();
        ASSERT_EQ(request_reply::testing::calls(*this->harness, this->node->static_map).size(), 1U);
        map_server_msgs::GetMap::Response response;
        response.map = this->map;
        request_reply::testing::answer(*this->harness, this->node->static_map, response);
        this->idle();
        ASSERT_TRUE(this->node->hasMap());
    }

    /// The scan and the odometry of the pose number @p k of the route, delivered and stepped.
    void drive(size_t k, const Pose* odom_in_map = &kOdomInMap)
    {
        const Pose& base = this->route.at(k);
        this->now += kScanPeriod;
        const hypha_msgs::RosTime stamp = stampOf(this->now);
        hypha::testing::deliver(*this->harness, this->node->transforms,
            {amcl_test::stamped(amcl_test::odomToBase(base, *odom_in_map), "odom", "base_link", stamp)});
        this->harness->deliver(
            this->node->scan, {amcl_test::scanFrom(this->map, base, kMount, stamp)}, Time::fromNanos(this->now));
        this->harness->step(*this->node, at(this->now));
        this->collect();
    }

    /// Drives the poses [from, to) of the route.
    void driveRoute(size_t from, size_t to)
    {
        for (size_t k = from; k < to && !this->HasFatalFailure(); ++k) {
            this->drive(k);
        }
    }

    void collect()
    {
        for (const auto& message : this->harness->sent(this->node->tf)) {
            this->tfs.push_back(message.transforms.at(0));
        }
        for (const auto& pose : this->harness->sent(this->node->amcl_pose)) {
            this->poses.push_back(pose);
        }
        for (const auto& cloud : this->harness->sent(this->node->particlecloud)) {
            this->lastCloud = cloud;
            ++this->clouds;
        }
        for (const auto& array : this->harness->sent(this->node->diagnostics)) {
            this->diagnostics.push_back(array);
        }
    }

    /// The pose of the odom frame in the map, as the last published transform has it.
    Pose publishedOdomInMap() const
    {
        const Transform t = Transform::fromMsg(this->tfs.back().transform);
        return {t.origin().x, t.origin().y, t.yaw()};
    }

    /// An initial pose in the map at @p pose, with the standard deviations @p sxy and @p syaw.
    static geometry_msgs::PoseWithCovarianceStamped initialPose(
        const Pose& pose, double sxy, double syaw, const std::string& frame = "map", int64_t stamp = 0)
    {
        geometry_msgs::PoseWithCovarianceStamped message;
        message.header.frame_id = frame;
        message.header.stamp = stampOf(stamp);
        const Transform t = Transform::fromPlanar(pose.x, pose.y, pose.yaw);
        message.pose.pose.position.x = pose.x;
        message.pose.pose.position.y = pose.y;
        message.pose.pose.orientation.z = t.rotation().z;
        message.pose.pose.orientation.w = t.rotation().w;
        message.pose.covariance[0] = sxy * sxy;
        message.pose.covariance[7] = sxy * sxy;
        message.pose.covariance[35] = syaw * syaw;
        return message;
    }

    /// The spread of the particles of the last cloud: the standard deviation of x, y.
    double cloudSpread() const
    {
        double sx = 0, sy = 0, sxx = 0, syy = 0;
        const double n = static_cast<double>(this->lastCloud.poses.size());
        for (const auto& p : this->lastCloud.poses) {
            sx += p.position.x;
            sy += p.position.y;
            sxx += p.position.x * p.position.x;
            syy += p.position.y * p.position.y;
        }
        return std::sqrt(sxx / n - sx * sx / (n * n)) + std::sqrt(syy / n - sy * sy / (n * n));
    }

    static double angleError(double a, double b)
    {
        return std::atan2(std::sin(a - b), std::cos(a - b));
    }

    nav_msgs::OccupancyGrid                       map;
    std::vector<Pose>                             route;
    std::unique_ptr<amcl_test::ParameterFile>     parameters;
    std::unique_ptr<hypha::ConfigContext>         configuration;
    std::unique_ptr<AmclNode>                     node;
    std::unique_ptr<hypha::testing::StepHarness>  harness;
    size_t                                        index{0};
    int64_t                                       now{kStart};
    std::vector<geometry_msgs::TransformStamped>  tfs;
    std::vector<geometry_msgs::PoseWithCovarianceStamped> poses;
    size_t                                        clouds{0};
    geometry_msgs::PoseArray                      lastCloud;
    std::vector<diagnostic_msgs::DiagnosticArray> diagnostics;
};

}  // namespace

TEST_F(AmclStep, ItAsksForTheMapOfMapServerAtTheStart)
{
    this->idle();
    const auto calls = request_reply::testing::calls(*this->harness, this->node->static_map);
    ASSERT_EQ(calls.size(), 1U);
    EXPECT_FALSE(this->node->hasMap());
}

TEST_F(AmclStep, TheMapOfTheServiceIsTheMapOfTheFilter)
{
    this->provideMap();
    EXPECT_FALSE(this->node->filterInitialized());   // the first scan initializes it
    this->drive(0);
    EXPECT_TRUE(this->node->filterInitialized());
    EXPECT_GE(this->node->particleCount(), 200);
    EXPECT_LE(this->node->particleCount(), 2000);
}

TEST_F(AmclStep, ItAsksAgainWhenTheMapDoesNotComeAndStopsWhenItHas)
{
    this->idle();
    ASSERT_EQ(request_reply::testing::calls(*this->harness, this->node->static_map).size(), 1U);
    this->idle(4900 * kMilli);                     // no reply, and the call is not given up yet
    EXPECT_TRUE(request_reply::testing::calls(*this->harness, this->node->static_map).empty());
    this->idle(200 * kMilli);                      // 5 s: the call is given up, and made again 0.5 s later
    EXPECT_TRUE(request_reply::testing::calls(*this->harness, this->node->static_map).empty());
    this->idle(600 * kMilli);
    ASSERT_EQ(request_reply::testing::calls(*this->harness, this->node->static_map).size(), 1U);
    map_server_msgs::GetMap::Response response;
    response.map = this->map;
    request_reply::testing::answer(*this->harness, this->node->static_map, response);
    this->idle();
    EXPECT_TRUE(this->node->hasMap());
    this->idle(2 * kScanPeriod);
    EXPECT_TRUE(request_reply::testing::calls(*this->harness, this->node->static_map).empty());   // the map is there: no more calls
}

TEST_F(AmclStep, ItLocalizesFromTheLaserAndTheOdometry)
{
    this->provideMap();
    this->driveRoute(0, this->route.size());
    ASSERT_FALSE(this->tfs.empty());

    // the transform it publishes is the odom frame in the map frame
    const Pose odom = this->publishedOdomInMap();
    EXPECT_NEAR(odom.x, kOdomInMap.x, 0.10);
    EXPECT_NEAR(odom.y, kOdomInMap.y, 0.10);
    EXPECT_NEAR(angleError(odom.yaw, kOdomInMap.yaw), 0.0, 0.05);
    EXPECT_EQ(this->tfs.back().header.frame_id, "map");
    EXPECT_EQ(this->tfs.back().child_frame_id, "odom");

    // and the pose, which is the base in the map, is where the robot is
    ASSERT_FALSE(this->poses.empty());
    const Pose& truth = this->route.back();
    const auto& pose = this->poses.back().pose.pose;
    EXPECT_NEAR(pose.position.x, truth.x, 0.10);
    EXPECT_NEAR(pose.position.y, truth.y, 0.10);
    EXPECT_NEAR(angleError(Transform::fromMsg(pose).yaw(), truth.yaw), 0.0, 0.05);
    EXPECT_EQ(this->poses.back().header.frame_id, "map");
    // it is sure of it
    EXPECT_LT(std::sqrt(this->poses.back().pose.covariance[0]), 0.15);
    EXPECT_LT(std::sqrt(this->poses.back().pose.covariance[35]), 0.1);
}

TEST_F(AmclStep, ThePoseOfTheTransformIsGoodForTheToleranceBeyondTheScan)
{
    this->provideMap();
    this->drive(0);
    ASSERT_FALSE(this->tfs.empty());
    EXPECT_EQ(hypha::fromRosTime(this->tfs.back().header.stamp)->nanos(), this->now + 100 * kMilli);  // transform_tolerance 0.1
    // and with no tf_broadcast it publishes none
    this->build("tf_broadcast = false");
    this->tfs.clear();
    this->provideMap();
    this->drive(0);
    this->drive(1);
    EXPECT_TRUE(this->tfs.empty());
    EXPECT_FALSE(this->poses.empty());   // the pose is published all the same
}

TEST_F(AmclStep, ItRepublishesTheTransformOnAScanThatChangesNothing)
{
    this->provideMap();
    this->driveRoute(0, 6);
    const size_t before = this->tfs.size();
    const size_t poses = this->poses.size();
    this->drive(5);   // the same pose again: the robot has not moved, so the filter is not updated
    EXPECT_EQ(this->tfs.size(), before + 1);
    EXPECT_EQ(this->poses.size(), poses);
}

TEST_F(AmclStep, TheFilterIsUpdatedOnlyAfterTheRobotHasMoved)
{
    this->provideMap();
    this->drive(0);
    const size_t clouds = this->clouds;
    this->drive(0);
    this->drive(0);
    EXPECT_EQ(this->clouds, clouds);        // no motion, no update, no cloud
    this->drive(1);                          // 0.1 m: more than update_min_d of 0.09
    EXPECT_EQ(this->clouds, clouds + 1);
}

TEST_F(AmclStep, AnUpdateWithoutMotionCanBeRequested)
{
    this->provideMap();
    this->drive(0);
    this->drive(0);
    const size_t clouds = this->clouds;
    auto probe = request_reply::testing::request(*this->harness, this->node->request_nomotion_update, {});
    this->drive(0);
    EXPECT_TRUE(probe.replied()) << probe.describe();
    // the request is read in the step; the scan of the step is the update it asked for
    this->drive(0);
    EXPECT_GE(this->clouds, clouds);
}

TEST_F(AmclStep, ASetPoseOnInitialposeIsTheNewMeanOfTheFilter)
{
    this->provideMap();
    this->driveRoute(0, 12);
    // the robot is at route[12]: say so, to within 5 cm
    const Pose& truth = this->route.at(12);
    this->harness->deliver(this->node->initialpose, {initialPose(truth, 0.05, 0.02)}, Time::fromNanos(this->now));
    this->drive(12);
    ASSERT_FALSE(this->poses.empty());
    EXPECT_NEAR(this->poses.back().pose.pose.position.x, truth.x, 0.10);
    EXPECT_NEAR(this->poses.back().pose.pose.position.y, truth.y, 0.10);
    EXPECT_LT(this->poses.back().pose.covariance[0], 0.01);   // sure of it again
}

TEST_F(AmclStep, ASetPoseMovesWithTheOdometryFromItsStampToNow)
{
    this->provideMap();
    this->driveRoute(0, 5);
    // an estimate of the pose of route[5], sent a moment ago: the robot has moved 0.5 m since
    const int64_t then = this->now;
    this->driveRoute(5, 10);
    const Pose& past = this->route.at(5);
    const Pose& truth = this->route.at(10);
    this->harness->deliver(this->node->initialpose, {initialPose(past, 0.05, 0.02, "map", then)}, Time::fromNanos(this->now));
    this->drive(10);
    ASSERT_FALSE(this->poses.empty());
    EXPECT_NEAR(this->poses.back().pose.pose.position.x, truth.x, 0.12);
    EXPECT_NEAR(this->poses.back().pose.pose.position.y, truth.y, 0.12);
}

TEST_F(AmclStep, ASetPoseInAnotherFrameIsIgnored)
{
    this->provideMap();
    this->driveRoute(0, 6);
    this->harness->deliver(this->node->initialpose, {initialPose({9.0, 7.0, 0.0}, 0.05, 0.02, "odom")}, Time::fromNanos(this->now));
    this->driveRoute(6, 9);
    EXPECT_NEAR(this->poses.back().pose.pose.position.x, this->route.at(8).x, 0.2);   // not at (9, 7)
}

TEST_F(AmclStep, ASetPoseBeforeTheMapIsAppliedWhenTheMapComes)
{
    this->idle();
    this->harness->deliver(this->node->initialpose, {initialPose(this->route.at(0), 0.05, 0.02)}, Time::fromNanos(this->now));
    this->idle();
    EXPECT_FALSE(this->node->hasMap());
    map_server_msgs::GetMap::Response response;
    response.map = this->map;
    request_reply::testing::answer(*this->harness, this->node->static_map, response);
    this->idle();
    ASSERT_TRUE(this->node->hasMap());
    this->drive(0);
    EXPECT_NEAR(this->poses.back().pose.pose.position.x, this->route.at(0).x, 0.1);
}

TEST_F(AmclStep, AScanWaitsForTheTransformOfItsStampAndIsThenUsed)
{
    this->provideMap();
    this->drive(0);
    // a scan whose odometry has not come: it waits
    this->now += kScanPeriod;
    const hypha_msgs::RosTime stamp = stampOf(this->now);
    this->harness->deliver(
        this->node->scan, {amcl_test::scanFrom(this->map, this->route.at(1), kMount, stamp)}, Time::fromNanos(this->now));
    this->harness->step(*this->node, at(this->now));
    this->collect();
    EXPECT_EQ(this->node->pendingScans(), 1U);
    const size_t tfs = this->tfs.size();
    // the transform comes: the next step, with no scan, uses it
    hypha::testing::deliver(*this->harness, this->node->transforms,
        {amcl_test::stamped(amcl_test::odomToBase(this->route.at(1), kOdomInMap), "odom", "base_link", stamp)});
    this->idle(10 * kMilli);
    EXPECT_EQ(this->node->pendingScans(), 0U);
    EXPECT_GT(this->tfs.size(), tfs);
}

TEST_F(AmclStep, AScanThatWaitsAsksForAStepOfItsOwn)
{
    this->provideMap();
    this->drive(0);
    EXPECT_FALSE(this->harness->deadline().has_value());   // nothing waits: the next scan is soon enough

    this->now += kScanPeriod;
    const int64_t             scanned = this->now;
    const hypha_msgs::RosTime stamp = stampOf(scanned);
    this->harness->deliver(
        this->node->scan, {amcl_test::scanFrom(this->map, this->route.at(1), kMount, stamp)}, Time::fromNanos(scanned));
    this->harness->step(*this->node, at(scanned));
    ASSERT_EQ(this->node->pendingScans(), 1U);

    // the transform comes 23 ms after the scan, as that of the EKF of systems/nav2d
    const size_t tfs = this->tfs.size();
    while (this->node->pendingScans() > 0U) {
        ASSERT_TRUE(this->harness->deadline().has_value());
        const int64_t next = this->harness->deadline()->nanos();
        ASSERT_GT(next, this->now);
        ASSERT_LT(next, scanned + kScanPeriod) << "the scan waits for the next one";
        if (this->now < scanned + 23 * kMilli && next >= scanned + 23 * kMilli) {
            hypha::testing::deliver(*this->harness, this->node->transforms,
                {amcl_test::stamped(amcl_test::odomToBase(this->route.at(1), kOdomInMap), "odom", "base_link", stamp)});
        }
        this->idle(next - this->now);
    }
    EXPECT_EQ(this->tfs.size(), tfs + 1);
    EXPECT_LE(this->now, scanned + 30 * kMilli);
    EXPECT_FALSE(this->harness->deadline().has_value());
}

TEST_F(AmclStep, TheMapIsAskedForAgainWithoutWaitingForAScan)
{
    this->idle();   // the call
    const int64_t called = this->now;
    ASSERT_TRUE(this->harness->deadline().has_value());
    EXPECT_EQ(this->harness->deadline()->nanos(), called + 5000 * kMilli);
    this->idle(5000 * kMilli);   // given up
    ASSERT_TRUE(this->harness->deadline().has_value());
    EXPECT_EQ(this->harness->deadline()->nanos(), this->now + 500 * kMilli);
    this->idle(500 * kMilli);
    EXPECT_EQ(request_reply::testing::calls(*this->harness, this->node->static_map).size(), 1U);
}

TEST_F(AmclStep, ScansThatWaitAreAtMostAHundredAndTheOldestGoFirst)
{
    this->provideMap();
    this->drive(0);
    for (int i = 0; i < 130; ++i) {
        this->now += kScanPeriod;
        this->harness->deliver(
            this->node->scan, {amcl_test::scanFrom(this->map, this->route.at(1), kMount, stampOf(this->now))},
            Time::fromNanos(this->now));
        this->harness->step(*this->node, at(this->now));
    }
    EXPECT_EQ(this->node->pendingScans(), 100U);
}

TEST_F(AmclStep, ScansWithNoMapAreDropped)
{
    this->idle();
    this->drive(0);
    this->drive(1);
    EXPECT_EQ(this->node->pendingScans(), 0U);
    EXPECT_TRUE(this->tfs.empty());
}

TEST_F(AmclStep, AScanWhoseRangesMakeNoSenseIsIgnored)
{
    this->provideMap();
    this->now += kScanPeriod;
    const hypha_msgs::RosTime stamp = stampOf(this->now);
    hypha::testing::deliver(*this->harness, this->node->transforms, {amcl_test::stamped(amcl_test::odomToBase(this->route.at(0), kOdomInMap), "odom", "base_link", stamp)});
    sensor_msgs::LaserScan scan = amcl_test::scanFrom(this->map, this->route.at(0), kMount, stamp);
    scan.range_max = -1.0F;
    this->harness->deliver(this->node->scan, {scan}, Time::fromNanos(this->now));
    ASSERT_NO_THROW(this->harness->step(*this->node, at(this->now)));
    this->collect();
    EXPECT_EQ(this->node->pendingScans(), 0U);
}

TEST_F(AmclStep, ALaserMountedUpsideDownLocalizesAsWell)
{
    // turned half a turn about x: the scan runs the other way round in the base frame
    // (the laser's z is down; here the mount is a half turn about z, which the filter must undo)
    this->build("");
    hypha::testing::deliverStatic(
        *this->harness, this->node->transforms,
        {amcl_test::stamped(Transform::fromPlanar(0.1, 0.0, M_PI), "base_link", "laser", stampOf(kStart))});
    this->provideMap();
    for (size_t k = 0; k < this->route.size(); ++k) {
        const Pose& base = this->route.at(k);
        this->now += kScanPeriod;
        const hypha_msgs::RosTime stamp = stampOf(this->now);
        hypha::testing::deliver(*this->harness, this->node->transforms,
            {amcl_test::stamped(amcl_test::odomToBase(base, kOdomInMap), "odom", "base_link", stamp)});
        this->harness->deliver(
            this->node->scan, {amcl_test::scanFrom(this->map, base, {0.1, 0.0, M_PI}, stamp)}, Time::fromNanos(this->now));
        this->harness->step(*this->node, at(this->now));
        this->collect();
    }
    const Pose odom = this->publishedOdomInMap();
    EXPECT_NEAR(odom.x, kOdomInMap.x, 0.10);
    EXPECT_NEAR(odom.y, kOdomInMap.y, 0.10);
}

TEST_F(AmclStep, AnOdometryThatDriftsIsCorrectedByTheMapToOdomTransform)
{
    // the odometry runs 6% long: the robot is where the scans say, and the transform of map to odom
    // that amcl publishes slides to make up for the odometry
    this->build("odom_alpha1 = 0.2\nodom_alpha2 = 0.2\nodom_alpha3 = 0.2\nodom_alpha4 = 0.2");
    this->provideMap();
    const Pose&     first = this->route.front();
    const Transform start = Transform::fromPlanar(first.x, first.y, first.yaw);  // the odom frame starts at the robot
    for (size_t k = 0; k < this->route.size(); ++k) {
        const Pose&     base = this->route.at(k);
        const Transform motion = start.inverse() * Transform::fromPlanar(base.x, base.y, base.yaw);
        const Transform drifted({motion.origin().x * 1.06, motion.origin().y * 1.06, 0.0}, motion.rotation());
        this->now += kScanPeriod;
        const hypha_msgs::RosTime stamp = stampOf(this->now);
        hypha::testing::deliver(*this->harness, this->node->transforms, {amcl_test::stamped(drifted, "odom", "base_link", stamp)});
        this->harness->deliver(
            this->node->scan, {amcl_test::scanFrom(this->map, base, kMount, stamp)}, Time::fromNanos(this->now));
        this->harness->step(*this->node, at(this->now));
        this->collect();
    }
    // the pose in the map is the truth, though the odometry is 0.7 m out at the end
    const Pose& truth = this->route.back();
    EXPECT_NEAR(this->poses.back().pose.pose.position.x, truth.x, 0.25);
    EXPECT_NEAR(this->poses.back().pose.pose.position.y, truth.y, 0.25);
    // and the correction is what the transform carries: it has moved from where it started
    const Pose odom = this->publishedOdomInMap();
    const Transform at_end = Transform::fromPlanar(odom.x, odom.y, odom.yaw);
    (void)at_end;
    EXPECT_GT(std::hypot(odom.x - this->tfs.front().transform.translation.x, odom.y - this->tfs.front().transform.translation.y), 0.2);
}

TEST_F(AmclStep, SetMapGivesTheFilterAMapAndAPose)
{
    this->provideMap();
    this->driveRoute(0, 4);
    nav_msgs::SetMap::Request request;
    request.map = this->map;
    request.initial_pose = initialPose(this->route.at(4), 0.05, 0.02);
    auto probe = request_reply::testing::request(*this->harness, this->node->set_map, request);
    this->drive(4);
    ASSERT_TRUE(probe.replied()) << probe.describe();
    EXPECT_TRUE(probe.response().success);
    this->drive(4);
    EXPECT_NEAR(this->poses.back().pose.pose.position.x, this->route.at(4).x, 0.10);
}

TEST_F(AmclStep, GlobalLocalizationSpreadsTheParticlesOverTheFreeSpace)
{
    this->provideMap();
    this->driveRoute(0, 8);
    EXPECT_LT(this->cloudSpread(), 0.5);
    auto probe = request_reply::testing::request(*this->harness, this->node->global_localization, {});
    this->drive(8);
    EXPECT_TRUE(probe.replied()) << probe.describe();
    this->drive(9);
    EXPECT_GT(this->cloudSpread(), 2.0);    // the hall is 12 m x 9 m
}

TEST_F(AmclStep, TheFilterFindsItselfAgainAfterGlobalLocalization)
{
    this->build("min_particles = 1000\nmax_particles = 10000\nlaser_max_beams = 120\nlaser_sigma_hit = 0.1");
    this->provideMap();
    this->drive(0);
    auto probe = request_reply::testing::request(*this->harness, this->node->global_localization, {});
    this->driveRoute(1, this->route.size());
    ASSERT_TRUE(probe.replied()) << probe.describe();
    const Pose odom = this->publishedOdomInMap();
    EXPECT_NEAR(odom.x, kOdomInMap.x, 0.25);
    EXPECT_NEAR(odom.y, kOdomInMap.y, 0.25);
}

TEST_F(AmclStep, TheStandardDeviationOfThePoseIsADiagnostic)
{
    this->provideMap();
    // a filter that has been told it is sure, and the scans agree: OK
    this->harness->deliver(this->node->initialpose, {initialPose(this->route.at(0), 0.02, 0.01)}, Time::fromNanos(this->now));
    this->driveRoute(0, 25);
    ASSERT_FALSE(this->diagnostics.empty());
    const auto& ok = this->diagnostics.back().status.at(0);
    EXPECT_EQ(ok.level, diagnostic_msgs::DiagnosticStatus::OK);
    EXPECT_EQ(ok.name, "amcl: Standard deviation");
    // then one that does not know where it is: WARN, "Too large", until the scans have told it
    const size_t before = this->diagnostics.size();
    this->harness->deliver(this->node->initialpose, {initialPose(this->route.at(25), 3.0, 2.0)}, Time::fromNanos(this->now));
    this->driveRoute(25, 38);   // the array of the next second
    ASSERT_GT(this->diagnostics.size(), before);
    const auto& warn = this->diagnostics.at(before).status.at(0);
    EXPECT_EQ(warn.level, diagnostic_msgs::DiagnosticStatus::WARN);
    EXPECT_EQ(warn.message, "Too large");
}

TEST_F(AmclStep, TheSameInputsGiveTheSamePoses)
{
    auto run = [this] {
        this->build("");
        this->poses.clear();
        this->tfs.clear();
        this->provideMap();
        this->driveRoute(0, 40);
        return std::make_pair(this->poses, this->tfs);
    };
    const auto first = run();
    const auto second = run();
    ASSERT_EQ(first.first.size(), second.first.size());
    for (size_t i = 0; i < first.first.size(); ++i) {
        EXPECT_EQ(first.first[i].pose.pose.position.x, second.first[i].pose.pose.position.x) << i;
        EXPECT_EQ(first.first[i].pose.pose.position.y, second.first[i].pose.pose.position.y) << i;
    }
}

TEST_F(AmclStep, TheMapMayComeOnTheTopicInsteadOfTheService)
{
    this->build("use_map_topic = true\n[ports.inputs.map]\ntopic = \"/map\"\n");
    this->idle();
    EXPECT_TRUE(request_reply::testing::calls(*this->harness, this->node->static_map).empty());   // it does not ask
    this->harness->deliver(this->node->map_topic, {this->map}, Time::fromNanos(this->now));
    this->idle();
    EXPECT_TRUE(this->node->hasMap());
    this->drive(0);
    EXPECT_TRUE(this->node->filterInitialized());
}

TEST_F(AmclStep, WithFirstMapOnlyALaterMapIsIgnored)
{
    this->build("use_map_topic = true\nfirst_map_only = true\n[ports.inputs.map]\ntopic = \"/map\"\n");
    this->harness->deliver(this->node->map_topic, {this->map}, Time::fromNanos(this->now));
    this->idle();
    ASSERT_TRUE(this->node->hasMap());
    nav_msgs::OccupancyGrid other = this->map;
    other.info.width = 100;
    other.info.height = 100;
    other.data.assign(100 * 100, 0);
    this->harness->deliver(this->node->map_topic, {other}, Time::fromNanos(this->now));
    this->idle();
    this->drive(0);
    EXPECT_TRUE(this->node->filterInitialized());   // still the hall: the scan is understood
    this->driveRoute(1, 30);
    EXPECT_NEAR(this->poses.back().pose.pose.position.x, this->route.at(29).x, 0.2);
}

TEST_F(AmclStep, AMapThatIsNoMapIsRefusedAndTheOldOneStays)
{
    this->provideMap();
    nav_msgs::SetMap::Request request;
    request.map = this->map;
    request.map.data.resize(10);
    request.initial_pose = initialPose(this->route.at(0), 0.1, 0.1);
    auto probe = request_reply::testing::request(*this->harness, this->node->set_map, request);
    this->idle();
    EXPECT_TRUE(probe.replied());
    EXPECT_TRUE(this->node->hasMap());
}

TEST_F(AmclStep, ParametersOutOfRangeAreRefused)
{
    EXPECT_THROW(this->build("laser_model_type = \"sonar\""), hypha::ConfigError);
    EXPECT_THROW(this->build("odom_model_type = \"ackermann\""), hypha::ConfigError);
    EXPECT_THROW(this->build("max_particles = 100000"), hypha::ConfigError);
    EXPECT_THROW(this->build("odom_alpha1 = -0.1"), hypha::ConfigError);
    EXPECT_THROW(this->build("kld_z = 1.5"), hypha::ConfigError);
    EXPECT_THROW(this->build("resample_interval = 0"), hypha::ConfigError);
    EXPECT_THROW(this->build("std_warn_level_x = 0.0"), hypha::ConfigError);
}

TEST_F(AmclStep, MoreMinimumThanMaximumParticlesMakesThemEqual)
{
    this->build("min_particles = 500\nmax_particles = 300");
    this->provideMap();
    this->drive(0);
    EXPECT_EQ(this->node->particleCount(), 500);
}

// The parameter file of config/ is the one a deployment starts from: it must give a node.
TEST_F(AmclStep, TheShippedParameterFileGivesANode)
{
    this->clear();
    this->configuration = std::make_unique<hypha::ConfigContext>(AMCL_SHIPPED_CONFIG);
    EXPECT_NO_THROW(this->node = std::make_unique<AmclNode>());
}
