#pragma once

// The helpers of the companions' bus tests, as Hypha's own tests have them (test_types.h there).

#include "hypha/hypha.h"
#include "hypha/testing/bus.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

namespace hypha_test {

/// @brief Run @p node in short bounded runs until @p done() holds, then return true.
/// A run of one millisecond does not prove that a subscriber or a cycle step has run.
/// Ends with false after @p limit of host time, or when a run fails.
template <typename Done>
bool runUntil(
    hypha::testing::Bus& node, Done&& done, std::chrono::milliseconds limit = std::chrono::seconds(20)
)
{
    const auto deadline = std::chrono::steady_clock::now() + limit;
    while (!done()) {
        if (std::chrono::steady_clock::now() >= deadline) {
            return false;
        }
        if (!node.runFor(hypha::Duration::fromMillis(1)).ok()) {
            return false;
        }
    }
    return true;
}

/// @brief A subscriber on @p topic whose callback keeps the newest message and the count.
template <typename M>
class Receiver
{
    using ConstPtr = typename hypha::testing::Subscriber<M>::ConstPtr;

    struct State
    {
        mutable std::mutex mutex;
        ConstPtr           newest;
        uint64_t           count{0};
    };

    struct Store
    {
        std::shared_ptr<State> state;

        void operator()(const ConstPtr& message) const
        {
            const std::lock_guard<std::mutex> lock(this->state->mutex);
            this->state->newest = message;
            this->state->count += 1U;
        }
    };

  public:
    explicit Receiver(const std::string& topic)
        : subscriber_(hypha::testing::Bus().subscribe<M>(hypha::Topic{topic}, Store{this->state_}))
    {
    }

    /// @brief The newest message, null before one arrives.
    ConstPtr newest() const
    {
        const std::lock_guard<std::mutex> lock(this->state_->mutex);
        return this->state_->newest;
    }

    uint64_t count() const
    {
        const std::lock_guard<std::mutex> lock(this->state_->mutex);
        return this->state_->count;
    }

  private:
    std::shared_ptr<State> state_ = std::make_shared<State>();
    hypha::testing::Subscriber<M>   subscriber_;
};

/// @brief A topic name unique to the running test.
/// The transport is a real shared-memory segment that outlives one test.
inline std::string testTopic(const std::string& name)
{
    const auto* running = ::testing::UnitTest::GetInstance()->current_test_info();
    if (running == nullptr) {
        return name;
    }
    return std::string("/") + running->test_suite_name() + "/" + running->name() + name;
}

}  // namespace hypha_test
