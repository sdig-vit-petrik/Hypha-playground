#pragma once

// A stand-in for autoware_utils_debug/time_keeper.hpp (autoware_utils 1.11.0). Upstream's TimeKeeper records how long
// each function took and publishes the tree over rclcpp (autoware_internal_debug_msgs); the core uses it only through
// `if (time_keeper_) st_ptr = std::make_unique<ScopedTimeTrack>(__func__, *time_keeper_)`. This one has the same names
// and keeps nothing. The node never makes one (publish_processing_time_detail is not offered), so the guarded paths
// do not run.

#include <string>

namespace autoware_utils_debug
{
class TimeKeeper
{
};

class ScopedTimeTrack
{
public:
  ScopedTimeTrack(const std::string &, TimeKeeper &) {}
  ScopedTimeTrack(const ScopedTimeTrack &) = delete;
  ScopedTimeTrack & operator=(const ScopedTimeTrack &) = delete;
};
}  // namespace autoware_utils_debug
