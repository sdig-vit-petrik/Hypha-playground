// The rig of the step tests of RosEkf: the node on the parameter file of the test, a
// StepHarness, a simulated clock that steps at the frequency of the node, and sources that give
// an input its samples at their own rate, stamped by the clock. Nothing here starts a node.

#ifndef ROBOT_LOCALIZATION_TEST_EKF_STEP_FIXTURE_H
#define ROBOT_LOCALIZATION_TEST_EKF_STEP_FIXTURE_H

#include <hypha/hypha.h>
#include <hypha/message_stamp.h>
#include <hypha/testing.h>

#include "robot_localization/ros_filter.h"

#include <gtest/gtest.h>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

namespace ekf_test {

using RobotLocalization::RosEkf;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kSecond = 1'000 * kMilli;
constexpr int64_t kStart = 20 * kSecond;
constexpr int64_t kStepPeriod = kSecond / 30;  // frequency = 30 in the parameter file
constexpr int64_t kSilenceLimit = 200 * kMilli;  // silence_ms of every input in the parameter file

inline hypha::Time timeAt(int64_t nanos)
{
    return hypha::Time::fromNanos(nanos);
}

inline hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = timeAt(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

inline hypha_msgs::RosTime stampAt(int64_t nanos)
{
    return hypha::toRosTime(timeAt(nanos));
}

inline geometry_msgs::Quaternion quaternionOf(double roll, double pitch, double yaw)
{
    tf2::Quaternion quat;
    quat.setRPY(roll, pitch, yaw);
    return tf2::toMsg(quat);
}

struct Rpy
{
    double roll;
    double pitch;
    double yaw;
};

inline Rpy rpyOf(const geometry_msgs::Quaternion& orientation)
{
    tf2::Quaternion quat;
    tf2::fromMsg(orientation, quat);
    Rpy rpy{};
    tf2::Matrix3x3(quat).getRPY(rpy.roll, rpy.pitch, rpy.yaw);
    return rpy;
}

/// The node on the parameter file of a test, and the harness that steps it.
class EkfRig
{
  public:
    explicit EkfRig(const char* parameterFile)
    {
        // The constructor reads the clock; simulated time keeps it at the test's start.
        EXPECT_TRUE(hypha::enableSimTime(timeAt(kStart)));
        this->configuration = std::make_unique<hypha::ConfigContext>(parameterFile);
        this->node = std::make_unique<RosEkf>();
        this->harness = std::make_unique<hypha::testing::StepHarness>(*this->node);
        this->clock = kStart;
    }

    ~EkfRig()
    {
        this->harness.reset();
        this->node.reset();
        this->configuration.reset();
        EXPECT_TRUE(hypha::disableSimTime());
    }

    /// Gives @p port the samples that @p make stamps every @p periodNanos, from the clock on.
    /// @p make is called with the stamp, in nanoseconds, and may keep state (a moving position).
    template <typename M, typename Make>
    void publish(hypha::Arrivals<M>& port, int64_t periodNanos, Make make)
    {
        this->sources.push_back(Source{[this, &port, periodNanos, make, due = this->clock]() mutable {
            std::vector<M> samples;
            for (; due <= this->clock; due += periodNanos) {
                samples.push_back(make(due));
            }
            if (!samples.empty()) {
                this->harness->deliver(port, std::move(samples), timeAt(this->clock));
            }
        }});
    }

    void clearSources()
    {
        this->sources.clear();
    }

    /// One step at the clock: the sources hand over what is due, the node steps, and the filtered
    /// state it sent, if any, is kept in `filtered`.
    void stepOnce()
    {
        for (Source& source : this->sources) {
            source.deliver();
        }
        this->harness->step(*this->node, stepAt(this->clock));
        const std::vector<nav_msgs::Odometry>& sent = this->harness->sent(this->node->odometry_filtered);
        if (!sent.empty()) {
            this->filtered = sent.back();
        }
        this->sentCount += sent.size();
        this->clock += kStepPeriod;
    }

    /// Steps at the frequency of the node for @p span.
    void run(int64_t span)
    {
        const int64_t end = this->clock + span;
        while (this->clock < end) {
            this->stepOnce();
        }
    }

    /// Initialises the filter at the origin with an absolute pose on pose0, as the tests that ran
    /// before did in the upstream process (the filter keeps its state from one test to the next
    /// there, and the differential tests rely on it).
    void initializeAtOrigin()
    {
        geometry_msgs::PoseWithCovarianceStamped pose;
        pose.pose.pose.orientation.w = 1;
        pose.header.frame_id = "odom";
        for (size_t ind = 0; ind < 36; ind += 7) {
            pose.pose.covariance[ind] = 1e-6;
        }
        this->publish(this->node->pose_inputs[0].port, kStepPeriod, [pose](int64_t stamp) mutable {
            pose.header.stamp = stampAt(stamp);
            return pose;
        });
        this->run(3 * kStepPeriod);
        this->clearSources();
        EXPECT_FALSE(this->filtered.header.frame_id.empty());
    }

    /// The resetFilter() of the upstream test: the set_pose input puts the state at the origin.
    void resetFilter()
    {
        geometry_msgs::PoseWithCovarianceStamped pose;
        pose.pose.pose.orientation.w = 1;
        pose.header.frame_id = "odom";
        for (size_t ind = 0; ind < 36; ind += 7) {
            pose.pose.covariance[ind] = 1e-6;
        }
        pose.header.stamp = stampAt(this->clock);
        this->harness->deliver(this->node->set_pose, {pose}, timeAt(this->clock));
        this->clearSources();
        this->stepOnce();
        this->stepOnce();
        const auto& position = this->filtered.pose.pose.position;
        EXPECT_LT(std::sqrt(position.x * position.x + position.y * position.y + position.z * position.z), 0.1);
    }

    std::unique_ptr<hypha::ConfigContext>        configuration;
    std::unique_ptr<RosEkf>                      node;
    std::unique_ptr<hypha::testing::StepHarness> harness;
    int64_t                                      clock{0};
    nav_msgs::Odometry                           filtered;
    size_t                                       sentCount{0};

  private:
    struct Source
    {
        std::function<void()> deliver;
    };

    std::vector<Source> sources;
};

}  // namespace ekf_test

#endif  // ROBOT_LOCALIZATION_TEST_EKF_STEP_FIXTURE_H
