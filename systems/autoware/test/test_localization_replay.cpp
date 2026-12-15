// The localization chain over the slice of the Isuzu bag: the map projection loader (the projection of config/map_projector_info.yaml), the
// Applanix driver on the bag's recorded GSOF records (the fix, the orientation and the speed of the INS, on the clock of the bag), the GNSS
// poser (the pose of the base link in the map), the initializer (the first pose is the initial pose), the gyro odometer (the INS speed and the
// IMU of the bag) and the EKF localizer (activated by its service). Each node is on its own harness with the parameter file of the system
// (config/), the output of one the input of the next, in the order of the bus.

#include "applanix_driver_replay/lvx_client_replay_node.h"
#include "autoware_ekf_localizer/ekf_localizer_node.h"
#include "autoware_gnss_poser/gnss_poser_node.h"
#include "autoware_gyro_odometer/gyro_odometer_node.h"
#include "autoware_map_projection_loader/map_projection_loader_node.h"
#include "autoware_system/isuzu_initializer.h"
#include "replay_support.h"

#include <hypha/tf/testing.h>
#include <hypha/testing/bus.h>
#include <request_reply/testing.h>

#include <autoware/geography_utils/projection.hpp>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>

namespace {

using autoware_test::stepAt;
using hypha::Time;
using hypha::testing::McapReplay;
using hypha::testing::StepHarness;

constexpr int64_t kMilli = 1'000'000;

template <typename M>
using Timed = std::vector<std::pair<Time, M>>;

struct Chain
{
    autoware_map_msgs::MapProjectorInfo                       info;
    std::vector<geometry_msgs::TransformStamped>              statics;
    Timed<applanix_msgs::NavigationSolutionGsof49>            records;        // the bag's, with the time they were sent
    Timed<sensor_msgs::NavSatFix>                             fixes;          // the driver's
    Timed<autoware_sensing_msgs::GnssInsOrientationStamped>   orientations;
    Timed<geometry_msgs::TwistWithCovarianceStamped>          vehicle_twists;
    Timed<geometry_msgs::PoseWithCovarianceStamped>           poses;          // the poser's
    geometry_msgs::PoseWithCovarianceStamped                  initial_pose;
    Timed<geometry_msgs::TwistWithCovarianceStamped>          twists;         // the gyro odometer's
    Timed<geometry_msgs::PoseStamped>                         ekf_poses;
    std::vector<geometry_msgs::TwistStamped>                  ekf_twists;
    std::vector<diagnostic_msgs::DiagnosticArray>             diagnostics;
    size_t                                                    ekf_steps{0};
    bool                                                      activated{false};
};

std::vector<geometry_msgs::TransformStamped> staticTransforms()
{
    McapReplay reader(autoware_test::kFixture, hypha::Hz(1.0));
    std::vector<geometry_msgs::TransformStamped> all;
    for (const auto& item : reader.read<tf2_msgs::TFMessage>("/tf_static")) {
        for (const auto& transform : item.message.transforms) {
            all.push_back(transform);
        }
    }
    return all;
}

// The loader runs where the launch runs it, in systems/autoware: the path of its file is relative to it.
void project(Chain& chain)
{
    const std::filesystem::path before = std::filesystem::current_path();
    std::filesystem::current_path(std::filesystem::path(AUTOWARE_CONFIG_DIR).parent_path());
    {
        hypha::testing::Bus                                             session("autoware_replay_loader", autoware_test::config("map_projection_loader.toml"));
        autoware_map_projection_loader::MapProjectionLoaderNode node;
        StepHarness                                             harness(node);
        harness.step(node, stepAt(1'656'075'302'000'000'000LL));
        for (const auto& message : harness.sent(node.map_projector_info)) {
            chain.info = message;
        }
    }
    std::filesystem::current_path(before);
}

void drive(Chain& chain)
{
    hypha::testing::Bus                                   session("autoware_replay_lvx", autoware_test::config("lvx_client.toml"));
    applanix_driver_replay::LvxClientReplayNode node;
    StepHarness                                   harness(node);
    McapReplay                                    replay(autoware_test::kFixture, hypha::Hz(100.0));
    replay.feed(node.ins_solution_49);
    replay.feed(node.ins_solution_rms_50);
    McapReplay reader(autoware_test::kFixture, hypha::Hz(100.0));
    for (const auto& item : reader.read<applanix_msgs::NavigationSolutionGsof49>("/lvx_client/gsof/ins_solution_49")) {
        chain.records.emplace_back(item.logTime, item.message);
    }
    while (replay.stepDue()) {
        const hypha::CycleTime time = replay.next(harness);
        harness.step(node, time);
        for (const auto& message : harness.sent(node.navsat)) {
            chain.fixes.emplace_back(time.now, message);
        }
        for (const auto& message : harness.sent(node.orientation)) {
            chain.orientations.emplace_back(time.now, message);
        }
        for (const auto& message : harness.sent(node.twist)) {
            chain.vehicle_twists.emplace_back(time.now, message);
        }
    }
}

void pose(Chain& chain)
{
    hypha::testing::Bus                        session("autoware_replay_poser", autoware_test::config("gnss_poser.toml"));
    autoware_gnss_poser::GnssPoserNode node;
    StepHarness                        harness(node);
    hypha::testing::deliverStatic(harness, node.transforms, chain.statics);
    harness.deliver(node.map_projector_info, chain.info, Time::fromNanos(chain.fixes.front().first.nanos() - 10 * kMilli));
    size_t next_orientation = 0;
    for (const auto& [at, fix] : chain.fixes) {
        // the orientation of the record of this fix (the driver sends both in one step)
        while (next_orientation < chain.orientations.size() && chain.orientations[next_orientation].first.nanos() <= at.nanos()) {
            harness.deliver(node.autoware_orientation, chain.orientations[next_orientation].second, Time::fromNanos(at.nanos() - kMilli));
            ++next_orientation;
        }
        harness.deliver(node.fix, std::vector<sensor_msgs::NavSatFix>{fix}, Time::fromNanos(at.nanos() - kMilli));
        harness.step(node, stepAt(at.nanos()));
        for (const auto& message : harness.sent(node.gnss_pose_cov)) {
            chain.poses.emplace_back(at, message);
        }
    }
}

void initialize(Chain& chain)
{
    hypha::testing::Bus                           session("autoware_replay_initializer", autoware_test::config("isuzu_initializer.toml"));
    autoware_system::IsuzuInitializerNode node;
    StepHarness                           harness(node);
    for (const auto& [at, message] : chain.poses) {
        harness.deliver(node.gnss_pose_cov, std::vector<geometry_msgs::PoseWithCovarianceStamped>{message}, Time::fromNanos(at.nanos() - kMilli));
        harness.step(node, stepAt(at.nanos()));
        for (const auto& initial : harness.sent(node.initialpose)) {
            chain.initial_pose = initial;
        }
    }
}

// The INS speed of the driver and the IMU of the bag, in the order of their times, through the gyro odometer (it steps on the IMU).
void fuse(Chain& chain)
{
    hypha::testing::Bus                              session("autoware_replay_gyro", autoware_test::config("gyro_odometer.toml"));
    autoware_gyro_odometer::GyroOdometerNode node;
    StepHarness                              harness(node);
    hypha::testing::deliverStatic(harness, node.transforms, chain.statics);
    McapReplay reader(autoware_test::kFixture, hypha::Hz(100.0));
    size_t     next_twist = 0;
    for (const auto& item : reader.read<sensor_msgs::Imu>("/sensing/imu/imu_data")) {
        std::vector<geometry_msgs::TwistWithCovarianceStamped> due;
        while (next_twist < chain.vehicle_twists.size() && chain.vehicle_twists[next_twist].first.nanos() <= item.logTime.nanos()) {
            due.push_back(chain.vehicle_twists[next_twist].second);
            ++next_twist;
        }
        if (!due.empty()) {
            harness.deliver(node.vehicle_twist, due, item.logTime);
        }
        harness.deliver(node.imu, std::vector<sensor_msgs::Imu>{item.message}, item.logTime);
        const int64_t at = item.logTime.nanos() + kMilli / 2;
        harness.step(node, stepAt(at));
        for (const auto& fused : harness.sent(node.twist_with_covariance)) {
            chain.twists.emplace_back(Time::fromNanos(at), fused);
        }
    }
}

void localize(Chain& chain)
{
    hypha::testing::Bus                              session("autoware_replay_ekf", autoware_test::config("ekf_localizer.toml"));
    autoware_ekf_localizer::EkfLocalizerNode node;
    StepHarness                              harness(node);
    ASSERT_FALSE(chain.poses.empty());
    const int64_t period = 20 * kMilli;   // predict_frequency 50 Hz
    int64_t       at = (chain.poses.front().first.nanos() / period + 1) * period;
    size_t        next = 0;
    size_t        next_twist = 0;

    std_srvs::SetBool::Request activate;
    activate.data = true;
    auto probe = request_reply::testing::request(harness, node.trigger_node, activate);
    harness.deliver(node.initialpose, std::vector<geometry_msgs::PoseWithCovarianceStamped>{chain.initial_pose}, Time::fromNanos(at - kMilli));

    for (; at < chain.poses.back().first.nanos() + period; at += period) {
        std::vector<geometry_msgs::PoseWithCovarianceStamped> poses_due;
        while (next < chain.poses.size() && chain.poses[next].first.nanos() < at) {
            poses_due.push_back(chain.poses[next].second);
            ++next;
        }
        if (!poses_due.empty()) {
            harness.deliver(node.in_pose_with_covariance, poses_due, Time::fromNanos(at - kMilli));
        }
        std::vector<geometry_msgs::TwistWithCovarianceStamped> twists_due;
        while (next_twist < chain.twists.size() && chain.twists[next_twist].first.nanos() < at) {
            twists_due.push_back(chain.twists[next_twist].second);
            ++next_twist;
        }
        if (!twists_due.empty()) {
            harness.deliver(node.in_twist_with_covariance, twists_due, Time::fromNanos(at - kMilli));
        }
        harness.step(node, stepAt(at));
        ++chain.ekf_steps;
        for (const auto& message : harness.sent(node.ekf_pose)) {
            chain.ekf_poses.emplace_back(Time::fromNanos(at), message);
        }
        for (const auto& message : harness.sent(node.ekf_twist)) {
            chain.ekf_twists.push_back(message);
        }
        for (const auto& message : harness.sent(node.diagnostics)) {
            chain.diagnostics.push_back(message);
        }
        if (chain.ekf_steps == 1) {
            chain.activated = probe.replied() && probe.response().success;
        }
    }
}

Chain upToTheDriver()
{
    Chain chain;
    chain.statics = staticTransforms();
    project(chain);
    drive(chain);
    return chain;
}

Chain run()
{
    Chain chain = upToTheDriver();
    pose(chain);
    initialize(chain);
    fuse(chain);
    localize(chain);
    return chain;
}

double distance(const geometry_msgs::Point& a, const geometry_msgs::Point& b)
{
    return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

double yawOf(const geometry_msgs::Quaternion& q)
{
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

}  // namespace

TEST(AutowareLocalizationReplay, TheLoaderSendsTheProjectionOfTheMapOnce)
{
    Chain chain;
    project(chain);
    EXPECT_EQ(chain.info.projector_type, autoware_map_msgs::MapProjectorInfo::LOCAL_CARTESIAN);
    EXPECT_EQ(chain.info.vertical_datum, "WGS84");
    EXPECT_NEAR(chain.info.map_origin.latitude, 40.81352651372146, 1e-12);
    EXPECT_NEAR(chain.info.map_origin.longitude, 29.362997372142644, 1e-12);
    EXPECT_FLOAT_EQ(chain.info.scale_factor, 1.0F);
}

TEST(AutowareLocalizationReplay, TheDriverMakesEachRecordAFixAnOrientationAndASpeedOnTheClock)
{
    const Chain chain = upToTheDriver();
    ASSERT_GT(chain.records.size(), 500U);
    ASSERT_EQ(chain.fixes.size(), chain.records.size());
    ASSERT_EQ(chain.orientations.size(), chain.records.size());
    ASSERT_EQ(chain.vehicle_twists.size(), chain.records.size());
    for (size_t i = 0; i < chain.fixes.size(); ++i) {
        const auto& [at, fix] = chain.fixes[i];
        const auto& record = chain.records[i].second;
        EXPECT_EQ(fix.header.frame_id, "gnss_ins_link");
        EXPECT_EQ(fix.header.stamp.secs, hypha::toRosTime(at).secs);   // time_source "now": the clock of the bag
        EXPECT_DOUBLE_EQ(fix.latitude, record.lla.latitude);
        EXPECT_DOUBLE_EQ(fix.longitude, record.lla.longitude);
        EXPECT_EQ(chain.orientations[i].second.header.frame_id, "gnss_ins_link");
        const auto& q = chain.orientations[i].second.orientation.orientation;
        EXPECT_NEAR(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w, 1.0, 1e-6);
        EXPECT_NEAR(chain.vehicle_twists[i].second.twist.twist.linear.x, record.total_speed, 0.5);
    }
}

TEST(AutowareLocalizationReplay, ThePoseIsTheMapPoseOfTheBaseLinkHeadedWhereTheVehicleGoes)
{
    Chain chain = upToTheDriver();
    pose(chain);
    ASSERT_EQ(chain.poses.size(), chain.fixes.size());
    // the direction the poses go, over 1 s, against the heading of the pose (the orientation of the INS through the static transforms):
    // a wrong frame of the INS orientation (NED for ENU) would show a heading 90 or 180 degrees off
    size_t compared = 0;
    for (size_t i = 0; i + 100 < chain.poses.size(); i += 50) {
        const auto& a = chain.poses[i].second.pose.pose;
        const auto& b = chain.poses[i + 100].second.pose.pose;
        const double travelled = std::hypot(b.position.x - a.position.x, b.position.y - a.position.y);
        ASSERT_GT(travelled, 3.0) << "the vehicle moves";
        const double motion = std::atan2(b.position.y - a.position.y, b.position.x - a.position.x);
        EXPECT_NEAR(std::remainder(yawOf(a.orientation) - motion, 2 * M_PI), 0.0, 10.0 * M_PI / 180.0) << "pose " << i;
        EXPECT_EQ(chain.poses[i].second.header.frame_id, "map");
        ++compared;
    }
    EXPECT_GT(compared, 5U);
}

TEST(AutowareLocalizationReplay, TheEkfFollowsTheGnssAtTheSpeedOfTheIns)
{
    const Chain chain = run();
    ASSERT_FALSE(chain.poses.empty());
    EXPECT_TRUE(chain.activated);
    EXPECT_EQ(chain.initial_pose.header.frame_id, "map");
    EXPECT_DOUBLE_EQ(chain.initial_pose.pose.pose.position.x, chain.poses.front().second.pose.pose.position.x);

    ASSERT_GT(chain.ekf_poses.size(), chain.ekf_steps - 5);
    EXPECT_GT(chain.ekf_steps, 250U);   // about 6 s at 50 Hz
    const auto& last_ekf = chain.ekf_poses.back().second.pose.position;
    const auto& last_gnss = chain.poses.back().second.pose.pose.position;
    std::printf("EKF at the end: %.3f, %.3f; GNSS: %.3f, %.3f (%.3f m apart)\n", last_ekf.x, last_ekf.y, last_gnss.x, last_gnss.y,
                distance(last_ekf, last_gnss));
    EXPECT_LT(distance(last_ekf, last_gnss), 1.0);
    // the EKF's heading is the INS's
    EXPECT_NEAR(std::remainder(yawOf(chain.ekf_poses.back().second.pose.orientation) - yawOf(chain.poses.back().second.pose.pose.orientation), 2 * M_PI),
                0.0, 3.0 * M_PI / 180.0);

    ASSERT_FALSE(chain.twists.empty());
    double mean_speed = 0.0;
    for (const auto& [at, twist] : chain.twists) {
        EXPECT_EQ(twist.header.frame_id, "base_link");
        mean_speed += twist.twist.twist.linear.x / static_cast<double>(chain.twists.size());
    }
    double ins_speed = 0.0;
    for (const auto& [at, record] : chain.records) {
        ins_speed += record.total_speed / static_cast<double>(chain.records.size());
    }
    std::printf("the vehicle: %zu twists, mean speed %.3f m/s; the INS: %.3f m/s\n", chain.twists.size(), mean_speed, ins_speed);
    EXPECT_NEAR(mean_speed, ins_speed, 0.2);
    EXPECT_NEAR(chain.ekf_twists.back().twist.linear.x, ins_speed, 0.5);

    ASSERT_FALSE(chain.diagnostics.empty());
    const std::string& message = chain.diagnostics.back().status.front().message;
    std::printf("EKF diagnostics at the end: %s\n", message.c_str());
    EXPECT_EQ(message.find("is not updated"), std::string::npos) << message;
    EXPECT_EQ(message.find("mahalanobis"), std::string::npos) << message;
}
