#pragma once

/// The simulator with a parameter file, stepped without a bus at the times a test names.

#include "soak_simulator/soak_simulator.h"

#include <hypha/testing.h>

#include <cstdint>
#include <string>

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kSecond = 1'000 * kMilli;
/// The first step.
constexpr int64_t kStart = 1'800'000'000 * kSecond;

struct Rig
{
    explicit Rig(const std::string& file = SOAK_SIMULATOR_CONFIG) : configuration(file), harness(node) {}

    /// The step @p elapsed_ns after the first.
    void step(int64_t elapsed_ns, int64_t start = kStart)
    {
        hypha::CycleTime time;
        time.now = hypha::Time::fromNanos(start + elapsed_ns);
        time.stamp = hypha::toRosTime(time.now);
        harness.step(node, time);
    }

    hypha::ConfigContext          configuration;
    soak_simulator::SoakSimulator node;
    hypha::testing::StepHarness   harness;
};
