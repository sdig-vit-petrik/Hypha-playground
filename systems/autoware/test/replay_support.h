#pragma once

// What the replay tests of the system share: the slice of the Isuzu bag and the configuration of the nodes.

#include <hypha/hypha.h>
#include <hypha/testing.h>
#include <hypha/testing/mcap_replay.h>

#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <vector>

namespace autoware_test {

inline const std::string kFixture = AUTOWARE_FIXTURE;
inline const std::string kCameraFixture = AUTOWARE_CAMERA_FIXTURE;

inline std::string config(const std::string& name)
{
    return std::string(AUTOWARE_CONFIG_DIR) + "/" + name;
}

/// The step at @p nanos of a clock that is the host's.
inline hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = hypha::Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

}  // namespace autoware_test
