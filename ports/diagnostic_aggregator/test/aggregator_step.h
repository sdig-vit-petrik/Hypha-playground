#pragma once

/// The fixture of the step tests of diagnostic_aggregator: the Aggregator runs one step at a time
/// on simulated time, without a bus (hypha::testing::StepHarness). The parameter file of each test
/// is its own TOML file, named by DIAGNOSTIC_AGGREGATOR_TEST_CONFIG.

#include <hypha/hypha.h>
#include <hypha/testing.h>

#include "diagnostic_aggregator/aggregator.h"

#include <gtest/gtest.h>

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace diagnostic_aggregator::test {

using diagnostic_msgs::DiagnosticArray;
using diagnostic_msgs::DiagnosticStatus;

/// One second of simulated time, in nanoseconds.
inline constexpr int64_t kSecond = 1'000'000'000;

class AggregatorStep : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        this->configuration = std::make_unique<hypha::ConfigContext>(DIAGNOSTIC_AGGREGATOR_TEST_CONFIG);
        ASSERT_TRUE(hypha::enableSimTime(hypha::Time::fromNanos(0)));
        this->node = std::make_unique<Aggregator>();
        this->harness = std::make_unique<hypha::testing::StepHarness>(*this->node);
    }

    void TearDown() override
    {
        this->harness.reset();
        this->node.reset();
        this->configuration.reset();
        hypha::disableSimTime();
    }

    /// Runs one step at @p seconds of simulated time. Samples given here are the input of this
    /// step only; their header stamp is the step time, as a publisher on the bus sets it.
    void runStep(int64_t seconds, std::vector<DiagnosticArray> samples = {})
    {
        const hypha::Time now = hypha::Time::fromNanos(seconds * kSecond);
        ASSERT_TRUE(hypha::setSimTime(now));
        if (!samples.empty()) {
            for (DiagnosticArray& sample : samples) {
                sample.header.stamp = hypha::toRosTime(now);
            }
            this->harness->set(this->node->diagnostics, std::move(samples));
        }
        hypha::CycleTime time;
        time.now = now;
        time.stamp = hypha::toRosTime(now);
        this->harness->step(*this->node, time);
    }

    /// The DiagnosticArray that the last step published on /diagnostics_agg.
    const DiagnosticArray& aggregate() const
    {
        return this->harness->sent(this->node->diagnostics_agg).back();
    }

    /// The statuses of the last step, by name.
    std::map<std::string, DiagnosticStatus> aggregateByName() const
    {
        std::map<std::string, DiagnosticStatus> byName;
        for (const DiagnosticStatus& status : this->aggregate().status) {
            byName[status.name] = status;
        }
        return byName;
    }

    std::unique_ptr<hypha::ConfigContext>        configuration;
    std::unique_ptr<Aggregator>                  node;
    std::unique_ptr<hypha::testing::StepHarness> harness;
};

}  // namespace diagnostic_aggregator::test
