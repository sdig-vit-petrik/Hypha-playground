#include "soak_probe/checks.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <numbers>

namespace {

using autoware_perception_msgs::ObjectClassification;
using autoware_perception_msgs::TrackedObjects;
using namespace soak_probe;

constexpr int64_t SECOND = 1'000'000'000;
constexpr int64_t BEGIN = 1'800'000'000 * SECOND;  // of a stamp

hypha_msgs::RosTime rosTime(int64_t nanos)
{
    hypha_msgs::RosTime stamp;
    stamp.secs = static_cast<uint32_t>(nanos / SECOND);
    stamp.nsecs = static_cast<uint32_t>(nanos % SECOND);
    return stamp;
}

nav_msgs::Odometry odometry(int64_t stamp, double x, double y, double yaw, const char* frame = "map")
{
    nav_msgs::Odometry message;
    message.header.stamp = rosTime(stamp);
    message.header.frame_id = frame;
    message.pose.pose.position.x = x;
    message.pose.pose.position.y = y;
    message.pose.pose.position.z = 0.0;
    message.pose.pose.orientation.x = message.pose.pose.orientation.y = 0.0;
    message.pose.pose.orientation.z = std::sin(yaw / 2.0);
    message.pose.pose.orientation.w = std::cos(yaw / 2.0);
    return message;
}

struct Thing
{
    double  x, y, yaw;
    uint8_t label{ObjectClassification::CAR};
    double  length{4.0}, width{2.0};
    uint8_t id{0};
};

TrackedObjects objects(int64_t stamp, const std::vector<Thing>& things, const char* frame = "map")
{
    TrackedObjects message;
    message.header.stamp = rosTime(stamp);
    message.header.frame_id = frame;
    for (const Thing& thing : things) {
        autoware_perception_msgs::TrackedObject object;
        object.classification.resize(1);
        object.classification[0].label = thing.label;
        object.object_id.uuid[0] = thing.id;
        object.kinematics.pose_with_covariance.pose = odometry(stamp, thing.x, thing.y, thing.yaw).pose.pose;
        object.shape.dimensions.x = thing.length;
        object.shape.dimensions.y = thing.width;
        message.objects.push_back(object);
    }
    return message;
}

TEST(Histogram, PercentilesAreWithinOnePercentAndTheMaximumIsExact)
{
    Histogram histogram;
    EXPECT_EQ(histogram.percentile(0.5), 0.0);
    for (int i = 1; i <= 1000; ++i) {
        histogram.add(i);
    }
    EXPECT_NEAR(histogram.percentile(0.50), 500.0, 5.5);
    EXPECT_NEAR(histogram.percentile(0.99), 990.0, 10.5);
    EXPECT_EQ(histogram.max(), 1000.0);
    histogram.add(0.0);
    histogram.add(1e12);
    EXPECT_EQ(histogram.count(), 1002U);
    EXPECT_NEAR(histogram.percentile(1.0), 1e6, 2e4);  // the last bin; max() stays exact
    EXPECT_EQ(histogram.max(), 1e12);
    histogram.clear();
    EXPECT_EQ(histogram.count(), 0U);
}

TEST(OutputWatch, TheGapIsTheLongestOneAndTheOpenOneCounts)
{
    OutputWatch watch;
    watch.begin(0);
    EXPECT_DOUBLE_EQ(watch.gap(3 * SECOND), 3.0);  // nothing came yet
    watch.message(4 * SECOND, 5'000'000);
    watch.message(5 * SECOND, -1);
    EXPECT_DOUBLE_EQ(watch.gap(6 * SECOND), 4.0);
    EXPECT_DOUBLE_EQ(watch.gap(20 * SECOND), 15.0);
    EXPECT_EQ(watch.count(), 2U);
    EXPECT_EQ(watch.future(), 1U);
    EXPECT_EQ(watch.latency().count(), 1U);
    EXPECT_DOUBLE_EQ(watch.latency().max(), 5.0);
    watch.next();
    EXPECT_EQ(watch.count(), 0U);
    EXPECT_DOUBLE_EQ(watch.gap(65 * SECOND), 60.0);  // a silence goes on across the windows
}

TEST(PoseCheck, ComparesWithTheTruthAtTheStampOfThePose)
{
    PoseCheck check;
    const double pi = std::numbers::pi;
    check.truth(odometry(BEGIN, 0.0, 0.0, pi - 0.1));
    check.estimate(odometry(BEGIN + 5'000'000, 5.3, 0.4, pi));  // waits: the truth is older
    EXPECT_EQ(check.compared(), 0U);
    check.truth(odometry(BEGIN + 10'000'000, 10.0, 0.0, -pi + 0.1));  // the heading goes through pi
    ASSERT_EQ(check.compared(), 1U);
    EXPECT_NEAR(check.horizontal().max(), 0.5, 1e-9);
    EXPECT_NEAR(check.heading().max(), 0.0, 1e-9);
    check.estimate(odometry(BEGIN + 10'000'000, 10.0, 0.0, -pi + 0.1 + pi / 180.0));  // the truth is there already
    ASSERT_EQ(check.compared(), 2U);
    EXPECT_NEAR(check.heading().max(), 1.0, 1e-6);
    EXPECT_EQ(check.unchecked(), 0U);
}

TEST(PoseCheck, APoseWithoutATruthIsUncheckedAndOneThatIsNotFiniteIsCounted)
{
    PoseCheck check;
    check.truth(odometry(BEGIN, 0.0, 0.0, 0.0));
    check.truth(odometry(BEGIN + SECOND, 0.0, 0.0, 0.0));
    check.estimate(odometry(BEGIN - 1, 0.0, 0.0, 0.0));               // older than all
    check.estimate(odometry(BEGIN + SECOND / 2, 0.0, 0.0, 0.0));      // in a hole of the truth
    check.estimate(odometry(BEGIN + SECOND, 0.0, 0.0, 0.0, "odom"));  // of another frame
    EXPECT_EQ(check.unchecked(), 3U);
    check.estimate(odometry(BEGIN + SECOND, std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0));
    EXPECT_EQ(check.notFinite(), 1U);
    EXPECT_EQ(check.compared(), 0U);
    check.next();
    EXPECT_EQ(check.unchecked() + check.notFinite(), 0U);
}

TEST(PoseCheck, WithoutASimulatorThePosesDoNotPileUp)
{
    PoseCheck check;
    for (int i = 0; i < 1000; ++i) {
        check.estimate(odometry(BEGIN + i, 0.0, 0.0, 0.0));
    }
    EXPECT_EQ(check.unchecked(), 1000U - 64U);
}

TEST(PoseCheck, ALongDriveIsComparedPoseForPoseAndAClockThatGoesBackStartsAgain)
{
    PoseCheck check;
    for (int i = 0; i < 1000; ++i) {
        const int64_t stamp = BEGIN + i * 10'000'000LL;
        check.truth(odometry(stamp, 0.1 * i, 0.0, 0.0));
        check.estimate(odometry(stamp - 5'000'000, 0.1 * i - 0.05, 0.02, 0.0));
    }
    EXPECT_EQ(check.compared(), 999U);  // the first is older than the first truth
    EXPECT_NEAR(check.horizontal().max(), 0.02, 1e-9);
    check.truth(odometry(BEGIN - SECOND, 7.0, 0.0, 0.0));
    check.estimate(odometry(BEGIN - SECOND, 7.0, 0.0, 0.0));
    EXPECT_EQ(check.compared(), 1000U);
    EXPECT_NEAR(check.horizontal().max(), 0.02, 1e-9);
}

struct TrackCase
{
    const char*        name;
    std::vector<Thing> truth, tracks;
    uint64_t           objects, missed, extra;
    double             error;  // the largest
};

TEST(TrackCheck, CountsMissedObjectsFalseTracksAndTheError)
{
    const double half_pi = std::numbers::pi / 2.0;
    const Thing  wall{0.0, 50.0, 0.0, ObjectClassification::UNKNOWN, 60.0, 0.5};
    const std::vector<TrackCase> cases{
        {"both found", {{0, 0, 0}, {20, 0, 0}}, {{20.3, 0, 0}, {0, 0.4, 0}}, 2, 0, 0, 0.4},
        {"one missed", {{0, 0, 0}, {20, 0, 0}}, {{0, 0, 0}}, 2, 1, 0, 0.0},
        {"a false track", {{0, 0, 0}}, {{0, 0, 0}, {9, 9, 0}}, 1, 0, 1, 0.0},
        {"beside the box is no match", {{0, 0, 0}}, {{0, 2.1, 0}}, 1, 1, 1, 0.0},
        {"along the box is one, turned with it", {{0, 0, half_pi}}, {{0, 2.9, 0}}, 1, 0, 0, 2.9},
        {"the second track of an object is false, the nearer one counts", {{0, 0, 0}}, {{1.5, 0, 0}, {0.5, 0, 0}}, 1, 0, 1, 0.5},
        {"one track is not two objects", {{0, 0, 0}, {3, 0, 0}}, {{1, 0, 0}}, 2, 1, 0, 1.0},
        {"a thing that stands there explains its tracks and is not missed", {wall}, {{-20, 50, 0}, {25, 50.5, 0}}, 0, 0, 0, 0.0},
        {"and leaves the others false", {wall}, {{0, 45, 0}}, 0, 0, 1, 0.0},
        {"nothing there, nothing seen", {}, {}, 0, 0, 0, 0.0},
    };
    for (const TrackCase& c : cases) {
        for (const bool truth_first : {true, false}) {
            SCOPED_TRACE(std::string(c.name) + (truth_first ? ", truth first" : ", tracks first"));
            TrackCheck check(1.0, 1'000'000);
            if (truth_first) {
                check.truth(objects(BEGIN, c.truth));
            }
            check.tracks(objects(BEGIN + 500'000, c.tracks));
            if (!truth_first) {
                check.truth(objects(BEGIN, c.truth));
            }
            EXPECT_EQ(check.frames(), 1U);
            EXPECT_EQ(check.of(TrackCheck::VEHICLE).objects, c.objects);
            EXPECT_EQ(check.of(TrackCheck::VEHICLE).missed, c.missed);
            EXPECT_EQ(check.extra(), c.extra);
            EXPECT_NEAR(check.error().max(), c.error, 1e-9);
            EXPECT_EQ(check.unchecked(), 0U);
        }
    }
}

TEST(TrackCheck, EachClassIsCountedApart)
{
    TrackCheck check(1.0, 1'000'000);
    check.truth(objects(BEGIN, {{0, 0, 0, ObjectClassification::BUS}, {20, 0, 0, ObjectClassification::TRUCK}, {40, 0, 0, ObjectClassification::BICYCLE},
                                {60, 0, 0, ObjectClassification::PEDESTRIAN}, {80, 0, 0, ObjectClassification::PEDESTRIAN}, {99, 0, 0, ObjectClassification::UNKNOWN}}));
    check.tracks(objects(BEGIN, {{0, 0, 0}, {60, 0, 0}}));
    const auto expect = [&](TrackCheck::Group group, uint64_t objects, uint64_t missed) {
        EXPECT_EQ(check.of(group).objects, objects);
        EXPECT_EQ(check.of(group).missed, missed);
    };
    expect(TrackCheck::VEHICLE, 2, 1);
    expect(TrackCheck::BICYCLE, 1, 1);
    expect(TrackCheck::PEDESTRIAN, 2, 1);
    check.next();
    expect(TrackCheck::PEDESTRIAN, 0, 0);
}

TEST(TrackCheck, AnObjectThatChangesItsTrackIsCountedForASecond)
{
    TrackCheck check(1.0, 1'000'000);
    const auto car = [](double x, uint8_t id) { return Thing{x, 0, 0, ObjectClassification::CAR, 4.0, 2.0, id}; };
    const auto frame = [&](int64_t at_ms, const std::vector<Thing>& tracks) {
        check.truth(objects(BEGIN + at_ms * 1'000'000, {car(0, 1), car(20, 2)}));
        check.tracks(objects(BEGIN + at_ms * 1'000'000, tracks));
    };
    frame(0, {car(0, 11), car(20, 12)});
    frame(100, {car(0, 11), car(20, 12)});
    EXPECT_EQ(check.switched(), 0U);
    frame(200, {car(0, 13), car(20, 12)});  // a new track
    EXPECT_EQ(check.switched(), 1U);
    frame(300, {car(0, 12), car(20, 13)});  // the two change places
    EXPECT_EQ(check.switched(), 3U);
    frame(400, {car(20, 13)});
    frame(900, {car(0, 14), car(20, 13)});  // lost for less than a second
    EXPECT_EQ(check.switched(), 4U);
    frame(1000, {car(20, 13)});
    check.next();
    frame(2000, {car(0, 15), car(20, 13)});  // for longer: it was found again, and is no change
    EXPECT_EQ(check.switched(), 0U);
}

TEST(TrackCheck, AFrameWithoutATruthIsUncheckedAndATrackThatIsNotFiniteIsCounted)
{
    TrackCheck check(1.0, 1'000'000);
    check.tracks(objects(BEGIN + 50'000'000, {}));
    check.truth(objects(BEGIN, {}));  // older: the truth of the tracks may still come
    EXPECT_EQ(check.unchecked(), 0U);
    check.truth(objects(BEGIN + 100'000'000, {}));
    EXPECT_EQ(check.unchecked(), 1U);
    check.tracks(objects(BEGIN + 100'000'000, {}, "base_link"));
    EXPECT_EQ(check.unchecked(), 2U);
    EXPECT_EQ(check.frames(), 0U);
    check.tracks(objects(BEGIN + 100'000'000, {{std::numeric_limits<double>::infinity(), 0, 0}}));
    EXPECT_EQ(check.notFinite(), 1U);
    EXPECT_EQ(check.frames(), 1U);
    for (int i = 0; i < 100; ++i) {  // no simulator: they do not pile up
        check.tracks(objects(BEGIN + SECOND + i * 100'000'000LL, {}));
    }
    EXPECT_EQ(check.unchecked(), 2U + 100U - 32U);
}

}  // namespace
