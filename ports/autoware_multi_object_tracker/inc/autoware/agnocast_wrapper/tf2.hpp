#pragma once

// hypha port: the transform buffer of the wrapper (tf2_ros::Buffer and its listener) is the TF input of the cycle (hypha::Transforms).
// This is the buffer of the core's lookups, with the calls of tf2_ros::Buffer that the odometry makes: a lookup of the transform of
// two frames at a time, or at the latest, which the node sets to the lookups of its Transforms port (UPSTREAM.md, "Stand-ins").

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>

namespace tf2
{
using Duration = std::chrono::nanoseconds;
struct TimePoint
{
};
inline constexpr TimePoint TimePointZero{};  // the latest transform

class TransformException : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};
}  // namespace tf2

namespace autoware::agnocast_wrapper
{
class Buffer
{
public:
  /// The transform that maps `source` into `target` at `at` (the latest when `at` is empty), or none.
  using Lookup = std::function<std::optional<geometry_msgs::msg::TransformStamped>(
    const std::string & target, const std::string & source, const std::optional<rclcpp::Time> & at)>;

  explicit Buffer(rclcpp::Clock::SharedPtr) {}

  void setLookup(Lookup lookup) { lookup_ = std::move(lookup); }

  bool canTransform(
    const std::string & target, const std::string & source, tf2::TimePoint, tf2::Duration,
    std::string * error_message = nullptr) const
  {
    const bool found = lookup_ && lookup_(target, source, std::nullopt).has_value();
    if (!found && error_message) {
      *error_message = "no transform from \"" + source + "\" to \"" + target + "\"";
    }
    return found;
  }

  geometry_msgs::msg::TransformStamped lookupTransform(
    const std::string & target, const std::string & source, tf2::TimePoint) const
  {
    return lookupOrThrow(target, source, std::nullopt);
  }

  /// tf2_ros::Buffer waits up to `timeout` for the transform; the cycle never waits (the lookup is of the samples it has).
  geometry_msgs::msg::TransformStamped lookupTransform(
    const std::string & target, const std::string & source, const rclcpp::Time & at, const rclcpp::Duration &) const
  {
    return lookupOrThrow(target, source, at);
  }

private:
  geometry_msgs::msg::TransformStamped lookupOrThrow(
    const std::string & target, const std::string & source, const std::optional<rclcpp::Time> & at) const
  {
    if (const auto found = lookup_ ? lookup_(target, source, at) : std::nullopt) {
      return *found;
    }
    throw tf2::TransformException(
      "no transform from \"" + source + "\" to \"" + target + "\"" + (at ? " at the requested time" : ""));
  }

  Lookup lookup_;
};

/// tf2_ros::TransformListener fills the buffer from /tf; the Transforms port of the cycle does.
class TransformListener
{
public:
  explicit TransformListener(Buffer &) {}
};
}  // namespace autoware::agnocast_wrapper
