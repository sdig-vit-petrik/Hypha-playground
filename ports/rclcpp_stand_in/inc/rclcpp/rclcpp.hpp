#pragma once

// hypha port: rclcpp is not here. The core of the tracker takes from it a time stamp and a duration, a clock that says "now", a
// logger and the macros that write to it; this header is those, on the SDK's time stamp (builtin_interfaces::msg::Time is the SDK's
// RosTime: secs and nsecs) and on its log (<hypha_log/hypha_log.h>), and nothing of rclcpp (UPSTREAM.md, "Stand-ins").
//
// The clock is a plain holder: the node sets it to the time of the step (`hypha::CycleTime::now`, which follows /clock in a replay),
// so everything that asks the clock "now" within a step gets the time of the step, as it does upstream in a callback.

// the generated header of a type with a time field also names builtin_interfaces::msg::Time
#include <std_msgs/msg/header.hpp>

#include <hypha_log/hypha_log.h>

#include <chrono>
#include <cstdio>
#include <cstdint>
#include <iomanip>
#include <memory>
#include <string>

enum rcl_clock_type_t { RCL_CLOCK_UNINITIALIZED = 0, RCL_ROS_TIME = 1, RCL_SYSTEM_TIME = 2, RCL_STEADY_TIME = 3 };

namespace rclcpp
{
class Duration
{
public:
  Duration(int32_t seconds, uint32_t nanoseconds)
  : nanoseconds_(static_cast<int64_t>(seconds) * 1'000'000'000LL + static_cast<int64_t>(nanoseconds))
  {
  }
  explicit Duration(int64_t nanoseconds) : nanoseconds_(nanoseconds) {}
  template <class Rep, class Period>
  Duration(const std::chrono::duration<Rep, Period> & duration)  // NOLINT(runtime/explicit)
  : nanoseconds_(std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count())
  {
  }
  // rclcpp::Duration::from_seconds: the nanoseconds of the std::chrono::duration<double>, truncated
  static Duration from_seconds(double seconds) { return Duration(static_cast<int64_t>(seconds * 1e9)); }
  int64_t nanoseconds() const { return nanoseconds_; }
  double seconds() const { return static_cast<double>(nanoseconds_) * 1e-9; }

  Duration operator+(const Duration & other) const { return Duration(nanoseconds_ + other.nanoseconds_); }
  Duration operator-(const Duration & other) const { return Duration(nanoseconds_ - other.nanoseconds_); }
  Duration operator-() const { return Duration(-nanoseconds_); }
  Duration operator*(double scale) const { return Duration(static_cast<int64_t>(static_cast<double>(nanoseconds_) * scale)); }
  bool operator<(const Duration & other) const { return nanoseconds_ < other.nanoseconds_; }
  bool operator>(const Duration & other) const { return nanoseconds_ > other.nanoseconds_; }
  bool operator<=(const Duration & other) const { return nanoseconds_ <= other.nanoseconds_; }
  bool operator>=(const Duration & other) const { return nanoseconds_ >= other.nanoseconds_; }
  bool operator==(const Duration & other) const { return nanoseconds_ == other.nanoseconds_; }
  bool operator!=(const Duration & other) const { return nanoseconds_ != other.nanoseconds_; }

private:
  int64_t nanoseconds_;
};

class Time
{
public:
  Time(int32_t seconds = 0, uint32_t nanoseconds = 0, rcl_clock_type_t clock_type = RCL_ROS_TIME)
  : nanoseconds_(static_cast<int64_t>(seconds) * 1'000'000'000LL + static_cast<int64_t>(nanoseconds)), clock_type_(clock_type)
  {
  }
  Time(int64_t nanoseconds, rcl_clock_type_t clock_type) : nanoseconds_(nanoseconds), clock_type_(clock_type) {}
  Time(const builtin_interfaces::msg::Time & stamp, rcl_clock_type_t clock_type = RCL_ROS_TIME)
  : Time(static_cast<int32_t>(stamp.secs), stamp.nsecs, clock_type)
  {
  }

  int64_t nanoseconds() const { return nanoseconds_; }
  double seconds() const { return static_cast<double>(nanoseconds_) * 1e-9; }
  rcl_clock_type_t get_clock_type() const { return clock_type_; }

  operator builtin_interfaces::msg::Time() const
  {
    builtin_interfaces::msg::Time stamp;
    stamp.secs = static_cast<uint32_t>(nanoseconds_ / 1'000'000'000LL);
    stamp.nsecs = static_cast<uint32_t>(nanoseconds_ % 1'000'000'000LL);
    return stamp;
  }

  Time operator+(const Duration & duration) const { return Time(nanoseconds_ + duration.nanoseconds(), clock_type_); }
  Time operator-(const Duration & duration) const { return Time(nanoseconds_ - duration.nanoseconds(), clock_type_); }
  Duration operator-(const Time & other) const { return Duration(nanoseconds_ - other.nanoseconds_); }
  Time & operator+=(const Duration & duration)
  {
    nanoseconds_ += duration.nanoseconds();
    return *this;
  }
  Time & operator-=(const Duration & duration)
  {
    nanoseconds_ -= duration.nanoseconds();
    return *this;
  }
  bool operator<(const Time & other) const { return nanoseconds_ < other.nanoseconds_; }
  bool operator>(const Time & other) const { return nanoseconds_ > other.nanoseconds_; }
  bool operator<=(const Time & other) const { return nanoseconds_ <= other.nanoseconds_; }
  bool operator>=(const Time & other) const { return nanoseconds_ >= other.nanoseconds_; }
  bool operator==(const Time & other) const { return nanoseconds_ == other.nanoseconds_; }
  bool operator!=(const Time & other) const { return nanoseconds_ != other.nanoseconds_; }

private:
  int64_t nanoseconds_;
  rcl_clock_type_t clock_type_;
};

/// The time of the step. The node calls `set(now)` at the start of each step.
class Clock
{
public:
  using SharedPtr = std::shared_ptr<Clock>;
  explicit Clock(rcl_clock_type_t clock_type = RCL_ROS_TIME) : now_(0, 0, clock_type) {}
  Time now() const { return now_; }
  void set(const Time & now) { now_ = Time(now.nanoseconds(), now_.get_clock_type()); }

private:
  Time now_;
};

/// Upstream's logger names the node; the log of the SDK names the module of the translation unit, so the logger is empty.
class Logger
{
};

inline Logger get_logger(const std::string &)
{
  return Logger();
}

}  // namespace rclcpp

namespace rclcpp::detail
{
// The message of an RCLCPP_ macro: upstream's are printf formats, the log of the SDK takes `{}` ones, so the message is formatted here.
inline std::string format_message(const char * message)
{
  return message;
}

template <typename... Args>
std::string format_message(const char * format, Args... args)
{
  const int size = std::snprintf(nullptr, 0, format, args...);  // NOLINT(runtime/printf)
  if (size <= 0) {
    return format;
  }
  std::string message(static_cast<size_t>(size), '\0');
  std::snprintf(message.data(), message.size() + 1, format, args...);  // NOLINT(runtime/printf)
  return message;
}
}  // namespace rclcpp::detail

// RCLCPP_<LEVEL>(logger, format, ...) is the log of the SDK; the throttled form takes the period in milliseconds and the clock
// that upstream measures it on (the log of the SDK measures it on the steady clock, so the clock is not read).
#define RCLCPP_DEBUG(logger, ...) HYPHA_LOG_DEBUG("{}", ::rclcpp::detail::format_message(__VA_ARGS__))
#define RCLCPP_INFO(logger, ...) HYPHA_LOG_INFO("{}", ::rclcpp::detail::format_message(__VA_ARGS__))
#define RCLCPP_WARN(logger, ...) HYPHA_LOG_WARN("{}", ::rclcpp::detail::format_message(__VA_ARGS__))
#define RCLCPP_ERROR(logger, ...) HYPHA_LOG_ERROR("{}", ::rclcpp::detail::format_message(__VA_ARGS__))
#define RCLCPP_WARN_THROTTLE(logger, clock, period_ms, ...)                                                                   \
  HYPHA_LOG_WARN_THROTTLE(static_cast<double>(period_ms) * 1e-3, "{}", ::rclcpp::detail::format_message(__VA_ARGS__))
#define RCLCPP_ERROR_THROTTLE(logger, clock, period_ms, ...)                                                                  \
  HYPHA_LOG_ERROR_THROTTLE(static_cast<double>(period_ms) * 1e-3, "{}", ::rclcpp::detail::format_message(__VA_ARGS__))
#define RCLCPP_ERROR_STREAM(logger, stream_arg)                                                                               \
  do {                                                                                                                         \
    std::ostringstream hypha_port_stream;                                                                                      \
    hypha_port_stream << stream_arg;                                                                                           \
    HYPHA_LOG_ERROR("{}", hypha_port_stream.str());                                                                            \
  } while (false)
#define RCLCPP_WARN_STREAM(logger, stream_arg)                                                                                \
  do {                                                                                                                         \
    std::ostringstream hypha_port_stream;                                                                                      \
    hypha_port_stream << stream_arg;                                                                                           \
    HYPHA_LOG_WARN("{}", hypha_port_stream.str());                                                                             \
  } while (false)
