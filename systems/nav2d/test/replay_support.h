#pragma once

// What the replay tests of the system share: the recorded mission, the golden outputs, and the time of the
// first step.

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>
#include <hypha/tf/testing.h>
#include <hypha/testing.h>
#include <hypha/testing/mcap_replay.h>
#include <hypha/tf/transforms.h>

#include <tf2_msgs/TFMessage.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace nav2d_test {

inline const std::string kFixture = NAV2D_FIXTURE;

inline std::string config(const std::string& name)
{
    return std::string(NAV2D_CONFIG_DIR) + "/" + name;
}

/// The first deadline of a replay at @p period: the first whole multiple strictly after @p first.
inline hypha::Time firstDeadline(hypha::Duration period, hypha::Time first)
{
    const int64_t p = period.nanos();
    return hypha::Time::fromNanos((first.nanos() / p + 1) * p);
}

/// The recorded messages of @p topic sent at @p at (their log time is the time of the step that sent them).
template <typename M>
std::vector<M> sentAt(const std::vector<hypha::testing::Recorded<M>>& golden, hypha::Time at)
{
    std::vector<M> found;
    for (const auto& item : golden) {
        if (item.logTime == at) {
            found.push_back(item.message);
        }
    }
    return found;
}

/// The recorded /tf and /tf_static, delivered to a node's Transforms port as McapReplay delivers a fed port: every
/// transform sent strictly before the deadline of the step, in log-time order. (McapReplay feeds Latest and
/// Arrivals ports only; a Transforms port is read from the file here.)
class RecordedTransforms
{
  public:
    explicit RecordedTransforms(const std::string& path = kFixture)
    {
        hypha::testing::McapReplay reader(path, hypha::Hz(1.0));
        for (const auto& item : reader.read<tf2_msgs::TFMessage>("/tf")) {
            for (const geometry_msgs::TransformStamped& transform : item.message.transforms) {
                dynamic_.push_back({item.logTime, transform});
            }
        }
        for (const auto& item : reader.read<tf2_msgs::TFMessage>("/tf_static")) {
            static_.insert(static_.end(), item.message.transforms.begin(), item.message.transforms.end());
        }
    }

    /// The static transforms, once, before the first step.
    void deliverStatic(hypha::testing::StepHarness& harness, hypha::Transforms& port) const
    {
        if (!static_.empty()) {
            hypha::testing::deliverStatic(harness, port, static_);
        }
    }

    /// The dynamic transforms sent before @p deadline that have not been delivered yet.
    void deliverBefore(hypha::testing::StepHarness& harness, hypha::Transforms& port, hypha::Time deadline)
    {
        std::vector<geometry_msgs::TransformStamped> batch;
        while (next_ < dynamic_.size() && dynamic_[next_].first < deadline) {
            batch.push_back(dynamic_[next_].second);
            ++next_;
        }
        if (!batch.empty()) {
            hypha::testing::deliver(harness, port, std::move(batch));
        }
    }

    size_t transforms() const
    {
        return dynamic_.size();
    }

  private:
    std::vector<std::pair<hypha::Time, geometry_msgs::TransformStamped>> dynamic_;
    std::vector<geometry_msgs::TransformStamped>                          static_;
    size_t                                                                next_{0};
};

}  // namespace nav2d_test
