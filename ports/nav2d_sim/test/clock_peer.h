#pragma once

// A participant of a clock driver, for a test: it answers each `/clock` sample on
// `/clock_progress`, as the runtime of a node does once the node has run the sample's deadlines.
// A driver steps only when every participant it expects has answered, so the test, which is not
// a cycle, answers for the node that the parameter file names. Hypha's own test of the clock
// driver (crates/hypha-cxx/test/test_clock_driver.cpp) does the same.

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>
#include <hypha/testing/raw_api.h>

#include <hypha_msgs/ReplayProgress.h>
#include <rosgraph_msgs/Clock.h>

#include <cstdint>
#include <cstring>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace nav2d_sim_test {

class ClockPeer
{
  public:
    /// @param onClock called with each `/clock` value (ns) before the answer, so that what it
    ///        publishes is stamped with that time and read by the driver's next step.
    explicit ClockPeer(std::string name, std::function<void(int64_t)> onClock = {})
        : name_(std::move(name)),
          onClock_(std::move(onClock)),
          progress_(hypha::testing::Bus().advertise<hypha_msgs::ReplayProgress>(hypha::Topic{"/clock_progress"}))
    {
        const hypha::testing::RawType clockType{
            .dataType = hypha::codec::dataType<rosgraph_msgs::Clock>(),
            .md5 = hypha::codec::md5Sum<rosgraph_msgs::Clock>()};
        auto subscribed =
            hypha::testing::subscribeRawOfType("/clock", clockType, [this](const hypha::testing::RawSample& sample) {
                if (sample.bytes.size() != 8) {
                    return;
                }
                uint32_t secs = 0;
                uint32_t nsecs = 0;
                std::memcpy(&secs, sample.bytes.data(), 4);
                std::memcpy(&nsecs, sample.bytes.data() + 4, 4);
                const uint64_t nanos = static_cast<uint64_t>(secs) * 1'000'000'000U + nsecs;
                this->clocks_.push_back(static_cast<int64_t>(nanos));
                if (this->onClock_) {
                    this->onClock_(static_cast<int64_t>(nanos));
                }
                hypha_msgs::ReplayProgress report;
                report.node = this->name_;
                report.clock_nanos = nanos;
                report.clock_sent_nanos = static_cast<uint64_t>(sample.transportSent.nanos());
                static_cast<void>(this->progress_.publish(report));
            });
        if (subscribed.has_value()) {
            this->clock_.emplace(std::move(*subscribed));
        }
    }

    bool subscribed() const
    {
        return this->clock_.has_value();
    }

    /// Every `/clock` value it has seen, in nanoseconds, in order: the start and then each step.
    const std::vector<int64_t>& clocks() const
    {
        return this->clocks_;
    }

  private:
    std::string                                        name_;
    std::function<void(int64_t)>                       onClock_;
    hypha::testing::Publisher<hypha_msgs::ReplayProgress>       progress_;
    std::optional<hypha::testing::RawSubscriber>                clock_;
    std::vector<int64_t>                               clocks_;
};

}  // namespace nav2d_sim_test
