#pragma once

// The part of rclcpp::Time and rclcpp::Duration that the gyro odometer core and its test use, on the SDK's time stamp
// (builtin_interfaces::msg::Time is the SDK's RosTime: secs and nsecs). The core's only use of rclcpp is to hold a
// stamp, to compare two and to take the difference in seconds; this file is those operations, and nothing of rclcpp.

// the generated header of a type with a time field also names builtin_interfaces::msg::Time
#include <std_msgs/msg/header.hpp>

#include <cstdint>

enum rcl_clock_type_t { RCL_CLOCK_UNINITIALIZED = 0, RCL_ROS_TIME = 1, RCL_SYSTEM_TIME = 2, RCL_STEADY_TIME = 3 };

namespace rclcpp
{
class Duration
{
public:
  explicit Duration(int64_t nanoseconds) : nanoseconds_(nanoseconds) {}
  // rclcpp::Duration::from_seconds: the nanoseconds of the std::chrono::duration<double>, truncated
  static Duration from_seconds(double seconds) { return Duration(static_cast<int64_t>(seconds * 1e9)); }
  int64_t nanoseconds() const { return nanoseconds_; }
  double seconds() const { return static_cast<double>(nanoseconds_) * 1e-9; }

private:
  int64_t nanoseconds_;
};

class Time
{
public:
  Time(int32_t seconds = 0, uint32_t nanoseconds = 0, rcl_clock_type_t = RCL_ROS_TIME)
  : nanoseconds_(static_cast<int64_t>(seconds) * 1'000'000'000LL + static_cast<int64_t>(nanoseconds))
  {
  }
  // rclcpp::Time(int64_t nanoseconds, rcl_clock_type_t): the time of a count of nanoseconds
  Time(int64_t nanoseconds, rcl_clock_type_t) : nanoseconds_(nanoseconds) {}
  Time(const builtin_interfaces::msg::Time & stamp) : Time(static_cast<int32_t>(stamp.secs), stamp.nsecs) {}

  int64_t nanoseconds() const { return nanoseconds_; }
  double seconds() const { return static_cast<double>(nanoseconds_) * 1e-9; }

  operator builtin_interfaces::msg::Time() const
  {
    builtin_interfaces::msg::Time stamp;
    stamp.secs = static_cast<uint32_t>(nanoseconds_ / 1'000'000'000LL);
    stamp.nsecs = static_cast<uint32_t>(nanoseconds_ % 1'000'000'000LL);
    return stamp;
  }

  Time operator+(const Duration & duration) const
  {
    Time result;
    result.nanoseconds_ = nanoseconds_ + duration.nanoseconds();
    return result;
  }
  Duration operator-(const Time & other) const { return Duration(nanoseconds_ - other.nanoseconds_); }
  bool operator<(const Time & other) const { return nanoseconds_ < other.nanoseconds_; }
  bool operator>(const Time & other) const { return nanoseconds_ > other.nanoseconds_; }
  bool operator<=(const Time & other) const { return nanoseconds_ <= other.nanoseconds_; }
  bool operator>=(const Time & other) const { return nanoseconds_ >= other.nanoseconds_; }
  bool operator==(const Time & other) const { return nanoseconds_ == other.nanoseconds_; }
  bool operator!=(const Time & other) const { return nanoseconds_ != other.nanoseconds_; }

private:
  int64_t nanoseconds_;
};
}  // namespace rclcpp
