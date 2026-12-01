// The step without a bus: hypha::testing::StepHarness runs GnssPoserNode::step() on the fixes, the projector info, the
// orientations and the transforms the test delivers. The cases are those of upstream's characterization test
// (test_gnss_poser_node_characterization.cpp): the gate, the three methods of the pose, the two sources of the
// orientation, the antenna transform and the covariance. The parameter file is the shipped
// config/autoware_gnss_poser.toml, a copy of it with some values changed for the cases that need them.

#include <hypha/hypha.h>
#include <hypha/testing.h>
#include <hypha/tf/testing.h>

#include "autoware_gnss_poser/gnss_poser_node.h"

#include <autoware/geography_utils/projection.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace {

using autoware_gnss_poser::GnssPoserNode;
using hypha::Time;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 20'000 * kMilli;

hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

// The shipped parameter file with the values of `replacements` ("key = " lines) set, written to the build directory.
std::string configWith(const std::string& name, const std::map<std::string, std::string>& replacements)
{
    std::ifstream shipped(GNSS_POSER_TEST_CONFIG);
    std::stringstream text;
    text << shipped.rdbuf();
    std::string content = text.str();
    for (const auto& [key, value] : replacements) {
        const std::string prefix = key + " = ";
        const auto        begin = content.find("\n" + prefix);
        EXPECT_NE(begin, std::string::npos) << key;
        const auto end = content.find('\n', begin + 1);
        content.replace(begin + 1, end - begin - 1, prefix + value);
    }
    const std::filesystem::path path = std::filesystem::path(GNSS_POSER_TEST_DIR) / (name + ".toml");
    std::ofstream(path) << content;
    return path.string();
}

autoware_map_msgs::MapProjectorInfo mgrsInfo()
{
    autoware_map_msgs::MapProjectorInfo info;
    info.projector_type = autoware_map_msgs::MapProjectorInfo::MGRS;
    info.vertical_datum = autoware_map_msgs::MapProjectorInfo::WGS84;
    info.mgrs_grid = "54SUE";
    return info;
}

autoware_map_msgs::MapProjectorInfo localInfo()
{
    autoware_map_msgs::MapProjectorInfo info;
    info.projector_type = autoware_map_msgs::MapProjectorInfo::LOCAL;
    return info;
}

autoware_map_msgs::MapProjectorInfo utmInfo()
{
    autoware_map_msgs::MapProjectorInfo info;
    info.projector_type = autoware_map_msgs::MapProjectorInfo::LOCAL_CARTESIAN_UTM;
    info.vertical_datum = autoware_map_msgs::MapProjectorInfo::WGS84;
    info.map_origin.latitude = 35.68;
    info.map_origin.longitude = 139.76;
    info.map_origin.altitude = 40.0;
    return info;
}

sensor_msgs::NavSatFix fix(double seconds, double latitude, double longitude, double altitude,
                           int status = sensor_msgs::NavSatStatus::STATUS_FIX)
{
    sensor_msgs::NavSatFix message;
    message.header.stamp = hypha::rosTimeFromSeconds(seconds);
    message.header.frame_id = "gnss";
    message.latitude = latitude;
    message.longitude = longitude;
    message.altitude = altitude;
    message.status.status = static_cast<int8_t>(status);
    message.position_covariance = {1.0, 0.0, 0.0, 0.0, 4.0, 0.0, 0.0, 0.0, 9.0};
    message.position_covariance_type = sensor_msgs::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
    return message;
}

sensor_msgs::NavSatFix referenceFix(double seconds = 20.0)
{
    return fix(seconds, 35.681236, 139.767125, 41.0);
}

geometry_msgs::Point antenna(const sensor_msgs::NavSatFix& message, const autoware_map_msgs::MapProjectorInfo& info)
{
    geographic_msgs::GeoPoint point;
    point.latitude = message.latitude;
    point.longitude = message.longitude;
    point.altitude = message.altitude;
    return autoware::geography_utils::project_forward(point, info);
}

geometry_msgs::TransformStamped transformOf(const std::string& parent, const std::string& child, double x, double yaw,
                                            double stamp = 0.0)
{
    geometry_msgs::TransformStamped transform;
    transform.header.frame_id = parent;
    transform.header.stamp = hypha::rosTimeFromSeconds(stamp);
    transform.child_frame_id = child;
    transform.transform.translation.x = x;
    transform.transform.rotation.z = std::sin(yaw / 2.0);
    transform.transform.rotation.w = std::cos(yaw / 2.0);
    return transform;
}

autoware_sensing_msgs::GnssInsOrientationStamped orientation(double yaw, double rmse)
{
    autoware_sensing_msgs::GnssInsOrientationStamped message;
    message.header.frame_id = "gnss";
    message.orientation.orientation.z = std::sin(yaw / 2.0);
    message.orientation.orientation.w = std::cos(yaw / 2.0);
    message.orientation.rmse_rotation_x = static_cast<float>(rmse);
    message.orientation.rmse_rotation_y = static_cast<float>(rmse);
    message.orientation.rmse_rotation_z = static_cast<float>(rmse);
    return message;
}

double yawOf(const geometry_msgs::Quaternion& q)
{
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

struct Rig
{
    explicit Rig(const std::string& config = GNSS_POSER_TEST_CONFIG) : configuration(config), node(), harness(node) {}

    // the harness keeps what the last step sent: the rig keeps all of it
    void step(int64_t nanos)
    {
        harness.step(node, stepAt(nanos));
        for (const auto& m : harness.sent(node.gnss_pose)) { pose_log.push_back(m); }
        for (const auto& m : harness.sent(node.gnss_pose_cov)) { pose_cov_log.push_back(m); }
        for (const auto& m : harness.sent(node.gnss_fixed)) { fixed_log.push_back(m); }
        for (const auto& m : harness.sent(node.tf)) { tf_log.push_back(m); }
    }

    void projector(const autoware_map_msgs::MapProjectorInfo& info)
    {
        harness.deliver(node.map_projector_info, info, Time::fromNanos(at));
        step(at);
        at += 10 * kMilli;
    }

    void orient(const autoware_sensing_msgs::GnssInsOrientationStamped& message)
    {
        harness.deliver(node.autoware_orientation, message, Time::fromNanos(at));
        at += 10 * kMilli;
    }

    void send(const sensor_msgs::NavSatFix& message)
    {
        harness.deliver(node.fix, std::vector<sensor_msgs::NavSatFix>{message}, Time::fromNanos(at));
        step(at + kMilli);
        at += 10 * kMilli;
    }

    size_t poses() const { return pose_log.size(); }
    size_t poseCovs() const { return pose_cov_log.size(); }
    size_t fixeds() const { return fixed_log.size(); }
    size_t tfs() const { return tf_log.size(); }

    const geometry_msgs::PoseStamped& lastPose() const { return pose_log.back(); }
    const geometry_msgs::PoseWithCovarianceStamped& lastPoseCov() const { return pose_cov_log.back(); }

    std::vector<geometry_msgs::PoseStamped>                pose_log;
    std::vector<geometry_msgs::PoseWithCovarianceStamped>  pose_cov_log;
    std::vector<autoware_internal_debug_msgs::BoolStamped> fixed_log;
    std::vector<tf2_msgs::TFMessage>                       tf_log;

    int64_t                     at = kStart;
    hypha::ConfigContext        configuration;
    GnssPoserNode               node;
    hypha::testing::StepHarness harness;
};

constexpr size_t kXX = 0, kYY = 7, kZZ = 14, kRoll = 21, kPitch = 28, kYaw = 35;

}  // namespace

TEST(GnssPoserStep, WithoutTheProjectorInfoAFixIsDroppedAndNothingIsSentNotEvenTheFixedFlag)
{
    Rig rig;
    rig.send(referenceFix());
    EXPECT_EQ(rig.poses() + rig.poseCovs() + rig.fixeds() + rig.tfs(), 0U);

    // a local projector changes nothing, neither by itself nor for the next fix
    rig.projector(localInfo());
    rig.send(referenceFix());
    EXPECT_EQ(rig.poses() + rig.poseCovs() + rig.fixeds() + rig.tfs(), 0U);

    // a usable one sends nothing by itself: the fixes dropped are not replayed
    rig.projector(mgrsInfo());
    EXPECT_EQ(rig.poses() + rig.poseCovs() + rig.fixeds() + rig.tfs(), 0U);

    // the next fix is processed: one of each
    rig.send(referenceFix());
    EXPECT_EQ(rig.poses(), 1U);
    EXPECT_EQ(rig.poseCovs(), 1U);
    EXPECT_EQ(rig.fixeds(), 1U);
    EXPECT_EQ(rig.tfs(), 1U);

    // the latest projector info wins: a local one switches it off again
    rig.projector(localInfo());
    rig.send(referenceFix());
    EXPECT_EQ(rig.poses(), 1U);
    EXPECT_EQ(rig.fixeds(), 1U);
}

TEST(GnssPoserStep, AFixThatIsNoFixSendsOnlyTheFixedFlagAsFalse)
{
    Rig rig;
    rig.projector(mgrsInfo());
    const auto message = fix(20.0, 35.681236, 139.767125, 41.0, sensor_msgs::NavSatStatus::STATUS_NO_FIX);
    rig.send(message);
    ASSERT_EQ(rig.fixeds(), 1U);
    EXPECT_FALSE(rig.fixed_log.back().data);
    EXPECT_EQ(rig.poses() + rig.poseCovs() + rig.tfs(), 0U);

    // SBAS and GBAS fixes pass
    rig.send(fix(20.1, 35.681236, 139.767125, 41.0, sensor_msgs::NavSatStatus::STATUS_SBAS_FIX));
    rig.send(fix(20.2, 35.681236, 139.767125, 41.0, sensor_msgs::NavSatStatus::STATUS_GBAS_FIX));
    EXPECT_EQ(rig.poses(), 2U);
    EXPECT_TRUE(rig.fixed_log.back().data);
}

TEST(GnssPoserStep, TheFixedFlagCarriesTheStampOfTheFix)
{
    Rig rig;
    rig.projector(mgrsInfo());
    rig.send(referenceFix(123.456));
    const auto flag = rig.fixed_log.back();
    EXPECT_EQ(flag.stamp.secs, 123U);
    EXPECT_EQ(flag.stamp.nsecs, 456'000'000U);
    EXPECT_EQ(rig.lastPose().header.stamp.secs, 123U);
    EXPECT_EQ(rig.lastPose().header.frame_id, "map");
}

TEST(GnssPoserStep, TheInstantMethodSendsTheProjectedAntennaPositionOfEveryFix)
{
    Rig rig;
    const auto info = mgrsInfo();
    rig.projector(info);
    rig.orient(orientation(0.0, 0.01));
    const auto message = referenceFix();
    rig.send(message);
    const auto expected = antenna(message, info);
    EXPECT_NEAR(rig.lastPose().pose.position.x, expected.x, 1e-9);
    EXPECT_NEAR(rig.lastPose().pose.position.y, expected.y, 1e-9);
    EXPECT_NEAR(rig.lastPose().pose.position.z, expected.z, 1e-9);
    // 54SUE is the grid of Tokyo: the position is within the 100 km square
    EXPECT_GT(expected.x, 0.0);
    EXPECT_LT(expected.x, 100'000.0);
}

TEST(GnssPoserStep, ALocalCartesianUtmProjectorTakesTheOriginOfTheMap)
{
    Rig rig;
    const auto info = utmInfo();
    rig.projector(info);
    rig.orient(orientation(0.0, 0.01));
    const auto message = referenceFix();
    rig.send(message);
    const auto expected = antenna(message, info);
    EXPECT_NEAR(rig.lastPose().pose.position.x, expected.x, 1e-9);
    EXPECT_NEAR(rig.lastPose().pose.position.y, expected.y, 1e-9);
    // the height is relative to the altitude of the origin
    EXPECT_NEAR(rig.lastPose().pose.position.z, 41.0 - 40.0, 1e-9);
    // the point is a few km from the origin
    EXPECT_LT(std::hypot(rig.lastPose().pose.position.x, rig.lastPose().pose.position.y), 10'000.0);
}

TEST(GnssPoserStep, TheAverageMethodWaitsForAFullBufferThenSendsTheMeanOfTheWindow)
{
    Rig rig(configWith("average", {{"buff_epoch", "3"}, {"gnss_pose_pub_method", "1"}}));
    const auto info = mgrsInfo();
    rig.projector(info);
    rig.orient(orientation(0.0, 0.01));
    const std::vector<sensor_msgs::NavSatFix> fixes = {
        fix(20.0, 35.681236, 139.767125, 41.0), fix(20.1, 35.681240, 139.767130, 41.5),
        fix(20.2, 35.681250, 139.767140, 42.0), fix(20.3, 35.681260, 139.767150, 43.0)};
    rig.send(fixes[0]);
    rig.send(fixes[1]);
    EXPECT_EQ(rig.poses(), 0U);   // buffering
    EXPECT_EQ(rig.fixeds(), 2U);  // the flag is sent each time
    rig.send(fixes[2]);
    ASSERT_EQ(rig.poses(), 1U);
    const auto p0 = antenna(fixes[0], info), p1 = antenna(fixes[1], info), p2 = antenna(fixes[2], info);
    EXPECT_NEAR(rig.lastPose().pose.position.x, (p0.x + p1.x + p2.x) / 3.0, 1e-9);
    EXPECT_NEAR(rig.lastPose().pose.position.y, (p0.y + p1.y + p2.y) / 3.0, 1e-9);
    // a sliding window: the next one drops the oldest
    rig.send(fixes[3]);
    const auto p3 = antenna(fixes[3], info);
    EXPECT_NEAR(rig.lastPose().pose.position.x, (p1.x + p2.x + p3.x) / 3.0, 1e-9);
    EXPECT_NEAR(rig.lastPose().pose.position.z, (p1.z + p2.z + p3.z) / 3.0, 1e-9);
}

TEST(GnssPoserStep, TheMedianMethodSendsTheMedianOfEachCoordinate)
{
    Rig rig(configWith("median", {{"buff_epoch", "3"}, {"gnss_pose_pub_method", "2"}}));
    const auto info = mgrsInfo();
    rig.projector(info);
    rig.orient(orientation(0.0, 0.01));
    // an outlier in the middle: the median ignores it, the mean does not
    const std::vector<sensor_msgs::NavSatFix> fixes = {
        fix(20.0, 35.681236, 139.767125, 41.0), fix(20.1, 35.690000, 139.780000, 90.0),
        fix(20.2, 35.681240, 139.767130, 41.5)};
    for (const auto& message : fixes) {
        rig.send(message);
    }
    ASSERT_EQ(rig.poses(), 1U);
    const auto p0 = antenna(fixes[0], info), p2 = antenna(fixes[2], info);
    EXPECT_NEAR(rig.lastPose().pose.position.x, std::max(p0.x, p2.x), 1e-9);   // x grows eastward: the larger of the pair
    EXPECT_NEAR(rig.lastPose().pose.position.z, 41.5, 1e-9);
}

TEST(GnssPoserStep, TheBufferIsNotFedByFixesThatAreNoFixOrDropped)
{
    Rig rig(configWith("buffered", {{"buff_epoch", "2"}, {"gnss_pose_pub_method", "1"}}));
    rig.send(referenceFix(20.0));   // no projector info: dropped, not buffered
    rig.projector(mgrsInfo());
    rig.send(fix(20.1, 35.681236, 139.767125, 41.0, sensor_msgs::NavSatStatus::STATUS_NO_FIX));
    rig.send(referenceFix(20.2));
    EXPECT_EQ(rig.poses(), 0U);     // one position in a buffer of two
    rig.send(referenceFix(20.3));
    EXPECT_EQ(rig.poses(), 1U);
}

TEST(GnssPoserStep, TheOrientationOfTheInsIsTheLastOneAndItsSquaredRmseIsTheCovariance)
{
    Rig rig;
    rig.projector(mgrsInfo());
    rig.orient(orientation(0.2, 0.5));
    rig.orient(orientation(M_PI / 2.0, 0.1));
    rig.send(referenceFix());
    EXPECT_NEAR(yawOf(rig.lastPose().pose.orientation), M_PI / 2.0, 1e-6);
    const auto cov = rig.lastPoseCov().pose.covariance;
    EXPECT_NEAR(cov[kRoll], 0.01, 1e-6);
    EXPECT_NEAR(cov[kPitch], 0.01, 1e-6);
    EXPECT_NEAR(cov[kYaw], 0.01, 1e-6);
}

TEST(GnssPoserStep, WithoutAnOrientationYetTheHeadingIsTheIdentityAndTheCovarianceOne)
{
    Rig rig;
    rig.projector(mgrsInfo());
    rig.send(referenceFix());
    EXPECT_NEAR(yawOf(rig.lastPose().pose.orientation), 0.0, 1e-12);
    EXPECT_DOUBLE_EQ(rig.lastPose().pose.orientation.w, 1.0);
    const auto cov = rig.lastPoseCov().pose.covariance;
    EXPECT_DOUBLE_EQ(cov[kRoll], 1.0);
    EXPECT_DOUBLE_EQ(cov[kPitch], 1.0);
    EXPECT_DOUBLE_EQ(cov[kYaw], 1.0);
    EXPECT_DOUBLE_EQ(cov[kXX], 1.0);
}

TEST(GnssPoserStep, TheHeadingOfTheMotionIsTheDirectionOfTheLastTwoPositionsAndNothingBeforeTheSecond)
{
    Rig rig(configWith("motion", {{"use_gnss_ins_orientation", "false"}}));
    const auto info = mgrsInfo();
    rig.projector(info);
    rig.orient(orientation(1.0, 0.01));   // ignored in this mode
    const auto first = fix(20.0, 35.681236, 139.767125, 41.0);
    const auto north = fix(20.1, 35.681336, 139.767125, 41.0);
    rig.send(first);
    EXPECT_NEAR(yawOf(rig.lastPose().pose.orientation), 0.0, 1e-9);   // no previous position: identity
    rig.send(north);
    const auto a = antenna(first, info), b = antenna(north, info);
    EXPECT_NEAR(yawOf(rig.lastPose().pose.orientation), std::atan2(b.y - a.y, b.x - a.x), 1e-6);
    EXPECT_NEAR(std::atan2(b.y - a.y, b.x - a.x), M_PI / 2.0, 0.05);   // north on the grid
    // the covariance of the orientation is a constant
    const auto cov = rig.lastPoseCov().pose.covariance;
    EXPECT_DOUBLE_EQ(cov[kRoll], 0.1);
    EXPECT_DOUBLE_EQ(cov[kPitch], 0.1);
    EXPECT_DOUBLE_EQ(cov[kYaw], 1.0);

    // the previous position survives a fix that is no fix
    rig.send(fix(20.2, 0.0, 0.0, 0.0, sensor_msgs::NavSatStatus::STATUS_NO_FIX));
    const auto east = fix(20.3, 35.681336, 139.767225, 41.0);
    rig.send(east);
    const auto c = antenna(east, info);
    EXPECT_NEAR(yawOf(rig.lastPose().pose.orientation), std::atan2(c.y - b.y, c.x - b.x), 1e-6);
}

TEST(GnssPoserStep, TheAntennaTransformIsComposedAndTheTransformOfTheBaseIsBroadcast)
{
    Rig rig;
    // the base link is 2 m ahead of the antenna in the frame of the antenna
    hypha::testing::deliverStatic(rig.harness, rig.node.transforms, {transformOf("gnss", "base_link", 2.0, 0.0)});
    const auto info = mgrsInfo();
    rig.projector(info);
    rig.orient(orientation(M_PI / 2.0, 0.01));   // the antenna looks north
    const auto message = referenceFix();
    rig.send(message);
    const auto a = antenna(message, info);
    // 2 m ahead along the heading: north
    EXPECT_NEAR(rig.lastPose().pose.position.x, a.x, 1e-6);
    EXPECT_NEAR(rig.lastPose().pose.position.y, a.y + 2.0, 1e-6);
    EXPECT_NEAR(yawOf(rig.lastPose().pose.orientation), M_PI / 2.0, 1e-6);

    // map to gnss_base_link carries that pose, as upstream's publish_tf does
    ASSERT_EQ(rig.tfs(), 1U);
    const auto broadcast = rig.tf_log.back();
    ASSERT_EQ(broadcast.transforms.size(), 1U);
    EXPECT_EQ(broadcast.transforms[0].header.frame_id, "map");
    EXPECT_EQ(broadcast.transforms[0].child_frame_id, "gnss_base_link");
    EXPECT_NEAR(broadcast.transforms[0].transform.translation.y, a.y + 2.0, 1e-6);
    EXPECT_EQ(broadcast.transforms[0].header.stamp.secs, rig.lastPose().header.stamp.secs);
}

TEST(GnssPoserStep, AnAntennaFrameWithoutATransformIsTheBaseLinkItself)
{
    Rig rig;
    const auto info = mgrsInfo();
    rig.projector(info);
    rig.orient(orientation(0.0, 0.01));
    const auto message = referenceFix();   // frame "gnss": no transform known
    rig.send(message);
    const auto a = antenna(message, info);
    EXPECT_NEAR(rig.lastPose().pose.position.x, a.x, 1e-9);
    EXPECT_NEAR(rig.lastPose().pose.position.y, a.y, 1e-9);

    // and the frame of the base link is the same frame: the identity without a lookup
    auto same = referenceFix(20.5);
    same.header.frame_id = "base_link";
    rig.send(same);
    EXPECT_NEAR(rig.lastPose().pose.position.x, a.x, 1e-9);
}

TEST(GnssPoserStep, ATransformThatChangesIsLookedUpAtTheStampOfEachFix)
{
    Rig rig;
    const auto info = mgrsInfo();
    rig.projector(info);
    rig.orient(orientation(0.0, 0.01));
    // a lever arm that grows from 1 m at 20 s to 3 m at 22 s
    hypha::testing::deliver(rig.harness, rig.node.transforms, {transformOf("gnss", "base_link", 1.0, 0.0, 20.0),
                                               transformOf("gnss", "base_link", 3.0, 0.0, 22.0)});
    const auto at20 = referenceFix(20.0), at21 = referenceFix(21.0);
    rig.send(at20);
    rig.send(at21);
    const auto a = antenna(at20, info);
    ASSERT_EQ(rig.poses(), 2U);
    EXPECT_NEAR(rig.pose_log[0].pose.position.x, a.x + 1.0, 1e-6);
    EXPECT_NEAR(rig.pose_log[1].pose.position.x, a.x + 2.0, 1e-6);   // 2 m halfway
}

TEST(GnssPoserStep, ThePositionCovarianceIsTheDiagonalOfTheFixUnlessItsTypeIsUnknown)
{
    Rig rig;
    rig.projector(mgrsInfo());
    rig.orient(orientation(0.0, 0.01));
    rig.send(referenceFix());
    auto cov = rig.lastPoseCov().pose.covariance;
    EXPECT_DOUBLE_EQ(cov[kXX], 1.0);
    EXPECT_DOUBLE_EQ(cov[kYY], 4.0);
    EXPECT_DOUBLE_EQ(cov[kZZ], 9.0);

    auto unknown = referenceFix(20.1);
    unknown.position_covariance_type = sensor_msgs::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
    rig.send(unknown);
    cov = rig.lastPoseCov().pose.covariance;
    EXPECT_DOUBLE_EQ(cov[kXX], 10.0);
    EXPECT_DOUBLE_EQ(cov[kYY], 10.0);
    EXPECT_DOUBLE_EQ(cov[kZZ], 10.0);
}

TEST(GnssPoserStep, AValueOutOfRangeStopsTheNodeFromStarting)
{
    // upstream: std::invalid_argument of the constructor
    {
        hypha::ConfigContext configuration(configWith("badmethod", {{"gnss_pose_pub_method", "3"}}));
        EXPECT_THROW(GnssPoserNode node, hypha::ConfigError);
    }
    {
        hypha::ConfigContext configuration(configWith("badbuffer", {{"buff_epoch", "0"}}));
        EXPECT_THROW(GnssPoserNode node, hypha::ConfigError);
    }
}

TEST(GnssPoserStep, SeveralFixesOfOneStepAreSeveralPoses)
{
    // a chunk of a bag at 100 Hz is 10 fixes in a step: each is a pose, a flag and a transform (the outputs' bound is the queue's)
    Rig rig;
    rig.projector(mgrsInfo());
    rig.orient(orientation(0.0, 0.01));
    std::vector<sensor_msgs::NavSatFix> fixes;
    for (int i = 0; i < 10; ++i) {
        fixes.push_back(fix(20.0 + 0.01 * i, 35.681236, 139.767125, 41.0));
    }
    rig.harness.deliver(rig.node.fix, fixes, Time::fromNanos(rig.at));
    rig.step(rig.at + kMilli);
    EXPECT_EQ(rig.poses(), 10U);
    EXPECT_EQ(rig.poseCovs(), 10U);
    EXPECT_EQ(rig.fixeds(), 10U);
    EXPECT_EQ(rig.tfs(), 10U);
}

TEST(GnssPoserStep, AStagnantFixMakesNoPoseUntilItsStampChanges)
{
    // the driver keeps sending its last fix: once the stamp has not changed for stagnation_ms, the input is stagnant
    Rig rig;
    rig.projector(mgrsInfo());
    rig.send(referenceFix(20.0));
    ASSERT_EQ(rig.poses(), 1U);

    rig.harness.setStagnant(rig.node.fix, true);
    rig.send(referenceFix(20.0));
    EXPECT_EQ(rig.poses() + rig.poseCovs() + rig.fixeds() + rig.tfs(), 4U) << "a stagnant fix sends nothing";

    // a fix with a new stamp ends it
    rig.harness.setStagnant(rig.node.fix, false);
    rig.send(referenceFix(20.1));
    EXPECT_EQ(rig.poses(), 2U);
}
