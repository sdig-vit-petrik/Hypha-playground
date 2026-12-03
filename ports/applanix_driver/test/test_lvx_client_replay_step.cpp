// The step without a bus: hypha::testing::StepHarness runs LvxClientReplayNode::step() on GSOF records the test delivers, with the shipped
// parameter file; and the records from their messages, against upstream's toRosMessage.

#include <hypha/hypha.h>
#include <hypha/testing.h>
#include <request_reply/testing.h>

#include "applanix_driver_replay/lvx_client_replay_node.h"
#include "applanix_driver_ros/conversions.h"
#include "gsof_from_ros.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

namespace {

using applanix_driver_replay::LvxClientReplayNode;
using hypha::Time;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 1'656'075'302'000 * kMilli;

hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

applanix_msgs::NavigationSolutionGsof49 solution(double latitude, double longitude, double heading_deg, float speed)
{
    applanix_msgs::NavigationSolutionGsof49 sol;
    sol.gps_time.week = 2215;
    sol.gps_time.time = 478'523'900;
    sol.status.imu_alignment = applanix_msgs::StatusGsof::FULL_NAV;
    sol.status.gnss = applanix_msgs::StatusGsof::FIXED_RTK_MODE;
    sol.lla.latitude = latitude;
    sol.lla.longitude = longitude;
    sol.lla.altitude = 50.16;
    // heading 0 is north: the speed is all north
    sol.velocity.north = static_cast<float>(speed * std::cos(heading_deg * M_PI / 180.0));
    sol.velocity.east = static_cast<float>(speed * std::sin(heading_deg * M_PI / 180.0));
    sol.velocity.down = 0.0F;
    sol.total_speed = speed;
    sol.roll = 0.5;
    sol.pitch = -1.0;
    sol.heading = heading_deg;
    sol.track_angle = heading_deg;
    sol.ang_rate_long = 0.1F;
    sol.ang_rate_trans = 0.2F;
    sol.ang_rate_down = 3.0F;
    sol.acc_long = 0.5F;
    sol.acc_trans = 0.1F;
    sol.acc_down = 9.8F;
    return sol;
}

applanix_msgs::NavigationPerformanceGsof50 rms()
{
    applanix_msgs::NavigationPerformanceGsof50 r;
    r.gps_time.week = 2215;
    r.gps_time.time = 478'523'800;
    r.pos_rms_error.north = 0.02F;
    r.pos_rms_error.east = 0.03F;
    r.pos_rms_error.down = 0.05F;
    r.vel_rms_error.north = 0.01F;
    r.vel_rms_error.east = 0.01F;
    r.vel_rms_error.down = 0.02F;
    r.attitude_rms_error_roll = 0.01F;
    r.attitude_rms_error_pitch = 0.02F;
    r.attitude_rms_error_heading = 0.05F;
    return r;
}

struct Rig
{
    Rig() : configuration(LVX_TEST_CONFIG), node(), harness(node) {}

    void send(const applanix_msgs::NavigationSolutionGsof49& message)
    {
        harness.deliver(node.ins_solution_49, std::vector<applanix_msgs::NavigationSolutionGsof49>{message}, Time::fromNanos(at));
        harness.step(node, stepAt(at + kMilli));
        at += 10 * kMilli;
    }

    int64_t                     at = kStart;
    hypha::ConfigContext        configuration;
    LvxClientReplayNode         node;
    hypha::testing::StepHarness harness;
};

}  // namespace

TEST(LvxClientReplay, TheRecordsOfTheirMessagesAreTheRecordsUpstreamMadeThemFrom)
{
    const auto message = solution(40.8134, 29.3632, 135.0, 7.5F);
    const auto record = applanix_driver_ros::fromRosMessage(message);
    // upstream's toRosMessage of the record is the message again, field for field (but the header, which upstream stamps)
    const auto again = applanix_driver_ros::toRosMessage(record);
    EXPECT_EQ(again.gps_time.week, message.gps_time.week);
    EXPECT_EQ(again.gps_time.time, message.gps_time.time);
    EXPECT_EQ(again.status.gnss, message.status.gnss);
    EXPECT_EQ(again.status.imu_alignment, message.status.imu_alignment);
    EXPECT_EQ(again.lla.latitude, message.lla.latitude);
    EXPECT_EQ(again.lla.longitude, message.lla.longitude);
    EXPECT_EQ(again.lla.altitude, message.lla.altitude);
    EXPECT_EQ(again.velocity.north, message.velocity.north);
    EXPECT_EQ(again.velocity.east, message.velocity.east);
    EXPECT_EQ(again.velocity.down, message.velocity.down);
    EXPECT_EQ(again.total_speed, message.total_speed);
    EXPECT_EQ(again.roll, message.roll);
    EXPECT_EQ(again.pitch, message.pitch);
    EXPECT_EQ(again.heading, message.heading);
    EXPECT_EQ(again.track_angle, message.track_angle);
    EXPECT_EQ(again.ang_rate_long, message.ang_rate_long);
    EXPECT_EQ(again.ang_rate_trans, message.ang_rate_trans);
    EXPECT_EQ(again.ang_rate_down, message.ang_rate_down);
    EXPECT_EQ(again.acc_long, message.acc_long);
    EXPECT_EQ(again.acc_trans, message.acc_trans);
    EXPECT_EQ(again.acc_down, message.acc_down);

    const auto r = rms();
    const auto rms_again = applanix_driver_ros::toRosMessage(applanix_driver_ros::fromRosMessage(r));
    EXPECT_EQ(rms_again.pos_rms_error.north, r.pos_rms_error.north);
    EXPECT_EQ(rms_again.vel_rms_error.down, r.vel_rms_error.down);
    EXPECT_EQ(rms_again.attitude_rms_error_heading, r.attitude_rms_error_heading);
}

TEST(LvxClientReplay, EachRecordIsAFixAnOrientationATwistAndAnImuOnTheClockOfTheStep)
{
    Rig rig;
    rig.send(solution(40.8134, 29.3632, 90.0, 7.5F));
    const auto fixes = rig.harness.sent(rig.node.navsat);
    ASSERT_EQ(fixes.size(), 1U);
    EXPECT_DOUBLE_EQ(fixes[0].latitude, 40.8134);
    EXPECT_DOUBLE_EQ(fixes[0].longitude, 29.3632);
    EXPECT_EQ(fixes[0].header.frame_id, "POS_REF");   // child_frame
    // time_source "now": the stamp is the step's, not the GPS time of the week
    EXPECT_EQ(fixes[0].header.stamp.secs, stepAt(kStart + kMilli).stamp.secs);
    EXPECT_EQ(fixes[0].header.stamp.nsecs, stepAt(kStart + kMilli).stamp.nsecs);

    const auto orientations = rig.harness.sent(rig.node.orientation);
    ASSERT_EQ(orientations.size(), 1U);
    EXPECT_EQ(orientations[0].header.frame_id, "gnss_ins_link");
    const auto& q = orientations[0].orientation.orientation;
    EXPECT_NEAR(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w, 1.0, 1e-9);

    const auto twists = rig.harness.sent(rig.node.twist);
    ASSERT_EQ(twists.size(), 1U);
    EXPECT_EQ(twists[0].header.frame_id, "base_link");
    // the speed of the vehicle is forward, as upstream's toTwistMsg gives it
    EXPECT_NEAR(std::hypot(twists[0].twist.twist.linear.x, twists[0].twist.twist.linear.y), 7.5, 1e-3);

    EXPECT_EQ(rig.harness.sent(rig.node.imu).size(), 1U);
    EXPECT_EQ(rig.harness.sent(rig.node.odometry).size(), 1U);
    EXPECT_EQ(rig.harness.sent(rig.node.gsof_49).size(), 1U);   // publish_gsof_msgs
    EXPECT_TRUE(rig.harness.sent(rig.node.tf).empty());         // publish_tf: false, as upstream's yaml
    EXPECT_TRUE(rig.node.hasLocalCartesian());
}

TEST(LvxClientReplay, TheRmsInUseIsTheLastOneAndGivesTheCovariances)
{
    Rig rig;
    rig.send(solution(40.8134, 29.3632, 0.0, 5.0F));
    const auto without = rig.harness.sent(rig.node.navsat);
    ASSERT_EQ(without.size(), 1U);
    rig.harness.deliver(rig.node.ins_solution_rms_50, rms(), Time::fromNanos(rig.at));
    rig.send(solution(40.8135, 29.3632, 0.0, 5.0F));
    const auto with = rig.harness.sent(rig.node.navsat);
    ASSERT_EQ(with.size(), 1U);
    EXPECT_NE(with[0].position_covariance, without[0].position_covariance);
    EXPECT_EQ(rig.harness.sent(rig.node.gsof_50).size(), 1U);   // the record again, once
    rig.send(solution(40.8136, 29.3632, 0.0, 5.0F));
    EXPECT_TRUE(rig.harness.sent(rig.node.gsof_50).empty());
    EXPECT_EQ(rig.harness.sent(rig.node.navsat)[0].position_covariance, with[0].position_covariance);
}

TEST(LvxClientReplay, SeveralRecordsOfAStepAreSeveralOutputs)
{
    Rig rig;
    std::vector<applanix_msgs::NavigationSolutionGsof49> records;
    for (int i = 0; i < 10; ++i) {
        records.push_back(solution(40.8134 + 1e-5 * i, 29.3632, 0.0, 5.0F));
    }
    rig.harness.deliver(rig.node.ins_solution_49, records, Time::fromNanos(rig.at));
    rig.harness.step(rig.node, stepAt(rig.at + kMilli));
    EXPECT_EQ(rig.harness.sent(rig.node.navsat).size(), 10U);
    EXPECT_EQ(rig.harness.sent(rig.node.twist).size(), 10U);
}

TEST(LvxClientReplay, TheServicesSetAndResetTheOriginOfTheOdometry)
{
    Rig rig;
    rig.send(solution(40.8134, 29.3632, 0.0, 5.0F));
    ASSERT_TRUE(rig.node.hasLocalCartesian());
    auto probe = request_reply::testing::request(rig.harness, rig.node.reset_origin, std_srvs::Empty::Request{});
    rig.harness.step(rig.node, stepAt(rig.at));
    ASSERT_TRUE(probe.replied());
    EXPECT_FALSE(rig.node.hasLocalCartesian());
    applanix_msgs::SetOrigin::Request request;
    request.latitude = 40.0;
    request.longitude = 29.0;
    request.altitude = 0.0;
    auto set = request_reply::testing::request(rig.harness, rig.node.set_origin, request);
    rig.harness.step(rig.node, stepAt(rig.at + kMilli));
    ASSERT_TRUE(set.replied());
    EXPECT_TRUE(rig.node.hasLocalCartesian());
}
