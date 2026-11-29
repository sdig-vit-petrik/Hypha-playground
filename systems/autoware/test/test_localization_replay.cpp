// The localization chain over the slice of the Isuzu bag: the GNSS fix of the bag through the adapter (the fix on the clock
// and in a frame of the tree, the projection of the map), the GNSS poser (the pose in the map), the initializer (the first
// pose is the initial pose, the speed over the poses is the twist of the vehicle), the gyro odometer (that twist and the IMU of
// the bag) and the EKF localizer (activated by its service). Each node is on its own harness with the parameter file of the
// system (config/), the output of one the input of the next, in the order of the bus.

#include "autoware_ekf_localizer/ekf_localizer_node.h"
#include "autoware_gyro_odometer/gyro_odometer_node.h"
#include "autoware_gnss_poser/gnss_poser_node.h"
#include "autoware_system/isuzu_adapter.h"
#include "autoware_system/isuzu_initializer.h"
#include "replay_support.h"

#include <autoware/geography_utils/projection.hpp>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdio>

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
    autoware_map_msgs::MapProjectorInfo                  info;
    Time                                                 info_at;
    Timed<sensor_msgs::NavSatFix>                        recorded_fixes;   // the bag's, with the time they were sent
    Timed<sensor_msgs::NavSatFix>                        fixes;            // the adapter's
    Timed<geometry_msgs::PoseWithCovarianceStamped>      poses;            // the poser's
    geometry_msgs::PoseWithCovarianceStamped             initial_pose;
    Timed<geometry_msgs::TwistWithCovarianceStamped>     vehicle_twists;   // the initializer's
    Timed<geometry_msgs::TwistWithCovarianceStamped>     twists;           // the gyro odometer's
    Timed<geometry_msgs::PoseStamped>                    ekf_poses;
    std::vector<geometry_msgs::TwistStamped>             ekf_twists;
    std::vector<diagnostic_msgs::DiagnosticArray>        diagnostics;
    std::vector<geometry_msgs::TransformStamped>         statics;
    size_t                                               ekf_steps{0};
    bool                                                 activated{false};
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

void adapt(Chain& chain)
{
    hypha::Node                     session("autoware_replay_adapter", autoware_test::config("isuzu_adapter.toml"));
    autoware_system::IsuzuAdapterNode node;
    StepHarness                     harness(node);
    McapReplay                      replay(autoware_test::kFixture, hypha::Hz(100.0));
    replay.feed(node.fix);
    McapReplay reader(autoware_test::kFixture, hypha::Hz(100.0));
    for (const auto& item : reader.read<sensor_msgs::NavSatFix>("/gnss/fix")) {
        chain.recorded_fixes.emplace_back(item.logTime, item.message);
    }
    while (replay.stepDue()) {
        const hypha::CycleTime time = replay.next(harness);
        harness.step(node, time);
        for (const auto& message : harness.sent(node.map_projector_info)) {
            chain.info = message;
            chain.info_at = time.now;
        }
        for (const auto& message : harness.sent(node.gnss_fix)) {
            chain.fixes.emplace_back(time.now, message);
        }
    }
}

void pose(Chain& chain)
{
    hypha::Node                       session("autoware_replay_poser", autoware_test::config("gnss_poser.toml"));
    autoware_gnss_poser::GnssPoserNode node;
    StepHarness                       harness(node);
    harness.deliverStatic(node.transforms, chain.statics);
    harness.deliver(node.map_projector_info, chain.info, chain.info_at);
    for (const auto& [at, fix] : chain.fixes) {
        harness.deliver(node.fix, std::vector<sensor_msgs::NavSatFix>{fix}, Time::fromNanos(at.nanos() - kMilli));
        harness.step(node, stepAt(at.nanos()));
        for (const auto& message : harness.sent(node.gnss_pose_cov)) {
            chain.poses.emplace_back(at, message);
        }
    }
}

void initialize(Chain& chain)
{
    hypha::Node                           session("autoware_replay_initializer", autoware_test::config("isuzu_initializer.toml"));
    autoware_system::IsuzuInitializerNode node;
    StepHarness                           harness(node);
    for (const auto& [at, message] : chain.poses) {
        harness.deliver(node.gnss_pose_cov, std::vector<geometry_msgs::PoseWithCovarianceStamped>{message}, Time::fromNanos(at.nanos() - kMilli));
        harness.step(node, stepAt(at.nanos()));
        for (const auto& initial : harness.sent(node.initialpose)) {
            chain.initial_pose = initial;
        }
        for (const auto& twist : harness.sent(node.vehicle_twist)) {
            chain.vehicle_twists.emplace_back(at, twist);
        }
    }
}

// The vehicle twists of the initializer and the IMU of the bag, in the order of their times, through the gyro odometer.
void fuse(Chain& chain)
{
    hypha::Node                              session("autoware_replay_gyro", autoware_test::config("gyro_odometer.toml"));
    autoware_gyro_odometer::GyroOdometerNode node;
    StepHarness                              harness(node);
    harness.deliverStatic(node.transforms, chain.statics);
    McapReplay reader(autoware_test::kFixture, hypha::Hz(100.0));
    const auto imus = reader.read<sensor_msgs::Imu>("/sensing/imu/imu_data");
    size_t     next_imu = 0;
    for (const auto& [at, twist] : chain.vehicle_twists) {
        // the IMU samples that were sent before this twist
        while (next_imu < imus.size() && imus[next_imu].logTime.nanos() <= at.nanos()) {
            harness.deliver(node.imu, std::vector<sensor_msgs::Imu>{imus[next_imu].message}, imus[next_imu].logTime);
            harness.step(node, stepAt(imus[next_imu].logTime.nanos() + kMilli / 2));
            for (const auto& fused : harness.sent(node.twist_with_covariance)) {
                chain.twists.emplace_back(Time::fromNanos(imus[next_imu].logTime.nanos() + kMilli / 2), fused);
            }
            ++next_imu;
        }
        harness.deliver(node.vehicle_twist, std::vector<geometry_msgs::TwistWithCovarianceStamped>{twist}, Time::fromNanos(at.nanos() - kMilli / 2));
        harness.step(node, stepAt(at.nanos()));
        for (const auto& fused : harness.sent(node.twist_with_covariance)) {
            chain.twists.emplace_back(at, fused);
        }
    }
}

void localize(Chain& chain)
{
    hypha::Node                          session("autoware_replay_ekf", autoware_test::config("ekf_localizer.toml"));
    autoware_ekf_localizer::EkfLocalizerNode node;
    StepHarness                          harness(node);
    ASSERT_FALSE(chain.poses.empty());
    const int64_t period = 20 * kMilli;   // predict_frequency 50 Hz
    int64_t       at = chain.poses.front().first.nanos();
    at = (at / period + 1) * period;
    size_t next = 0;
    size_t next_twist = 0;

    std_srvs::SetBool::Request activate;
    activate.data = true;
    auto probe = harness.request(node.trigger_node, activate);
    harness.deliver(node.initialpose, std::vector<geometry_msgs::PoseWithCovarianceStamped>{chain.initial_pose}, Time::fromNanos(at - kMilli));

    for (; at < chain.poses.back().first.nanos() + period; at += period) {
        std::vector<geometry_msgs::PoseWithCovarianceStamped> due;
        while (next < chain.poses.size() && chain.poses[next].first.nanos() < at) {
            due.push_back(chain.poses[next].second);
            ++next;
        }
        if (!due.empty()) {
            harness.deliver(node.in_pose_with_covariance, due, Time::fromNanos(at - kMilli));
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

Chain run()
{
    Chain chain;
    chain.statics = staticTransforms();
    adapt(chain);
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

TEST(AutowareLocalizationReplay, TheAdapterPutsTheFixesOnTheClockAndInAFrameOfTheTree)
{
    Chain chain;
    adapt(chain);
    ASSERT_GT(chain.recorded_fixes.size(), 500U);
    ASSERT_EQ(chain.fixes.size(), chain.recorded_fixes.size());

    // the projection of the map: once, before the first fix, as the file says
    EXPECT_EQ(chain.info.projector_type, "LocalCartesian");
    EXPECT_EQ(chain.info.vertical_datum, "WGS84");
    EXPECT_NEAR(chain.info.map_origin.latitude, 40.81352651372146, 1e-12);
    EXPECT_NEAR(chain.info.map_origin.longitude, 29.362997372142644, 1e-12);

    for (size_t i = 0; i < chain.fixes.size(); ++i) {
        const auto& [at, fix] = chain.fixes[i];
        const auto& recorded = chain.recorded_fixes[i].second;
        EXPECT_EQ(fix.header.frame_id, "gnss_ins_link");
        EXPECT_EQ(recorded.header.frame_id, "POS_REF");
        EXPECT_EQ(hypha::toRosTime(at).secs, fix.header.stamp.secs);   // the time of the step
        EXPECT_DOUBLE_EQ(fix.latitude, recorded.latitude);
        EXPECT_DOUBLE_EQ(fix.longitude, recorded.longitude);
        EXPECT_DOUBLE_EQ(fix.altitude, recorded.altitude);
        EXPECT_EQ(fix.status.status, recorded.status.status);
        // the recording's stamp is a time of the GPS week: nowhere near the clock of the bag
        EXPECT_LT(recorded.header.stamp.secs, 1'000'000U);
        EXPECT_GT(fix.header.stamp.secs, 1'600'000'000U);
    }
}

TEST(AutowareLocalizationReplay, ThePoserPutsEveryFixInTheMapAtTheLeverArmOfTheAntenna)
{
    Chain chain;
    chain.statics = staticTransforms();
    adapt(chain);
    pose(chain);
    ASSERT_EQ(chain.poses.size(), chain.fixes.size());

    // the pose is the pose of the base link: the antenna, and the lever arm of the static transforms between them
    const geometry_msgs::TransformStamped* base_to_sensor_kit = nullptr;
    const geometry_msgs::TransformStamped* sensor_kit_to_ins = nullptr;
    for (const auto& transform : chain.statics) {
        if (transform.child_frame_id == "sensor_kit_base_link" && transform.header.frame_id == "base_link") {
            base_to_sensor_kit = &transform;
        }
        if (transform.child_frame_id == "gnss_ins_link" && transform.header.frame_id == "sensor_kit_base_link") {
            sensor_kit_to_ins = &transform;
        }
    }
    ASSERT_NE(base_to_sensor_kit, nullptr);
    ASSERT_NE(sensor_kit_to_ins, nullptr);
    // the base link as the antenna sees it: the static transforms from the base link to the INS, composed
    const auto toIsometry = [](const geometry_msgs::TransformStamped& transform) {
        Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
        const auto& q = transform.transform.rotation;
        result.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
        result.translation() = Eigen::Vector3d(transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z);
        return result;
    };
    const double lever = (toIsometry(*base_to_sensor_kit) * toIsometry(*sensor_kit_to_ins)).translation().norm();
    std::printf("the lever arm of the INS: %.6f m\n", lever);
    ASSERT_GT(lever, 1e-6);

    for (size_t i = 0; i < chain.poses.size(); i += 20) {
        const auto& [at, pose_cov] = chain.poses[i];
        geographic_msgs::GeoPoint point;
        point.latitude = chain.fixes[i].second.latitude;
        point.longitude = chain.fixes[i].second.longitude;
        point.altitude = chain.fixes[i].second.altitude;
        const geometry_msgs::Point antenna = autoware::geography_utils::project_forward(point, chain.info);
        EXPECT_EQ(pose_cov.header.frame_id, "map");
        EXPECT_NEAR(distance(pose_cov.pose.pose.position, antenna), lever, 1e-6) << "fix " << i;
        EXPECT_NEAR(pose_cov.pose.covariance[0], chain.fixes[i].second.position_covariance[0], 1e-12);
    }
}

TEST(AutowareLocalizationReplay, TheFirstPoseIsTheInitialPoseAndTheEkfFollowsTheGnss)
{
    const Chain chain = run();
    ASSERT_FALSE(chain.poses.empty());
    EXPECT_TRUE(chain.activated);
    // the initial pose is the first pose of the poser, once
    EXPECT_EQ(chain.initial_pose.header.frame_id, "map");
    EXPECT_EQ(chain.initial_pose.header.stamp.nsecs, chain.poses.front().second.header.stamp.nsecs);
    EXPECT_DOUBLE_EQ(chain.initial_pose.pose.pose.position.x, chain.poses.front().second.pose.pose.position.x);

    // the EKF sends a pose on each of its periods from the one after the initial pose
    ASSERT_GT(chain.ekf_poses.size(), chain.ekf_steps - 5);
    EXPECT_GT(chain.ekf_steps, 250U);   // about 6 s at 50 Hz
    // the EKF is where the GNSS is, at the end: it has only the poses to go by
    const auto& last_ekf = chain.ekf_poses.back().second.pose.position;
    const auto& last_gnss = chain.poses.back().second.pose.pose.position;
    std::printf("EKF at the end: %.3f, %.3f; GNSS: %.3f, %.3f (%.3f m apart)\n", last_ekf.x, last_ekf.y, last_gnss.x, last_gnss.y,
                distance(last_ekf, last_gnss));
    EXPECT_LT(distance(last_ekf, last_gnss), 1.0);
    // and everything it sent is in the map frame
    for (const auto& [at, ekf_pose] : chain.ekf_poses) {
        ASSERT_EQ(ekf_pose.header.frame_id, "map");
        ASSERT_TRUE(std::isfinite(ekf_pose.pose.position.x) && std::isfinite(ekf_pose.pose.position.y));
    }

    // the twist of the gyro odometer: the speed of the vehicle, which the EKF has followed
    ASSERT_FALSE(chain.twists.empty());
    double mean_speed = 0.0;
    for (const auto& [at, twist] : chain.twists) {
        EXPECT_EQ(twist.header.frame_id, "base_link");
        mean_speed += twist.twist.twist.linear.x / static_cast<double>(chain.twists.size());
    }
    const double path = std::hypot(chain.poses.back().second.pose.pose.position.x - chain.poses.front().second.pose.pose.position.x,
                                   chain.poses.back().second.pose.pose.position.y - chain.poses.front().second.pose.pose.position.y);
    const double seconds = static_cast<double>(chain.poses.back().first.nanos() - chain.poses.front().first.nanos()) * 1e-9;
    std::printf("the vehicle: %zu twists, mean speed %.3f m/s; %.2f m in %.2f s (%.3f m/s)\n", chain.twists.size(), mean_speed, path, seconds,
                path / seconds);
    EXPECT_NEAR(mean_speed, path / seconds, 0.3);
    EXPECT_NEAR(chain.ekf_twists.back().twist.linear.x, mean_speed, 0.5);

    // the diagnostics: the poses and the twists arrive, nothing is gated out
    ASSERT_FALSE(chain.diagnostics.empty());
    const std::string& message = chain.diagnostics.back().status.front().message;
    std::printf("EKF diagnostics at the end: %s\n", message.c_str());
    EXPECT_EQ(message.find("is not updated"), std::string::npos) << message;
    EXPECT_EQ(message.find("mahalanobis"), std::string::npos) << message;
}

}  // namespace
