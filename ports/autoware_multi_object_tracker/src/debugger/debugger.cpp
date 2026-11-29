// Copyright 2024 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "debugger.hpp"

#include <algorithm>
#include <chrono>
#include <string>
#include <unordered_map>

namespace autoware::multi_object_tracker
{
TrackerDebugger::TrackerDebugger(
  rclcpp::Logger logger, rclcpp::Clock::SharedPtr clock, const Settings & settings)
: debug_settings_(settings), logger_(logger), clock_(clock)
{
  // initialize timestamps
  const rclcpp::Time now = clock_->now();
  last_input_stamp_ = now;
  stamp_process_start_ = now;
  stamp_process_end_ = now;
  stamp_publish_start_ = now;
  stamp_publish_output_ = now;
  last_non_warning_timestamp_ = now;
}

void TrackerDebugger::updateDiagnosticValues(double min_extrapolation_time, size_t published_count)
{
  diagnostic_values_.min_extrapolation_time = min_extrapolation_time;
  diagnostic_values_.published_trackers_count = published_count;
}

TrackerDebugger::TimingCheckResult TrackerDebugger::checkDelayTiming(double delay) const
{
  if (delay == 0.0) {
    return {"[OK] Not calculated", diagnostic_msgs::msg::DiagnosticStatus::OK};
  }
  if (delay < debug_settings_.diagnostics_warn_delay) {
    return {"[OK] Within limits", diagnostic_msgs::msg::DiagnosticStatus::OK};
  }
  if (delay < debug_settings_.diagnostics_error_delay) {
    return {"[WARN] Exceeded warn threshold", diagnostic_msgs::msg::DiagnosticStatus::WARN};
  }
  return {"[ERROR] Exceeded error threshold", diagnostic_msgs::msg::DiagnosticStatus::ERROR};
}

TrackerDebugger::TimingCheckResult TrackerDebugger::checkExtrapolationTiming(
  double extrapolation_time, const rclcpp::Time & timestamp)
{
  if (extrapolation_time <= debug_settings_.diagnostics_warn_extrapolation) {
    last_non_warning_timestamp_ = timestamp;
    return {
      "[OK] Extrapolation time is within safe limits. ",
      diagnostic_msgs::msg::DiagnosticStatus::OK};
  }

  // If this is the first time a warning occurs, initialize the timestamp
  if (last_non_warning_timestamp_.nanoseconds() == 0) {
    last_non_warning_timestamp_ = timestamp;
  }

  // Calculate consecutive warning duration in seconds
  const double consecutive_warning_duration_s =
    std::chrono::duration<double>(
      std::chrono::nanoseconds((timestamp - last_non_warning_timestamp_).nanoseconds()))
      .count();

  // Check if warnings have persisted beyond the allowed duration
  if (consecutive_warning_duration_s > debug_settings_.diagnostics_error_extrapolation) {
    return {
      "[ERROR] Extrapolation time exceeded the warning threshold of " +
        std::to_string(debug_settings_.diagnostics_warn_extrapolation) + " for " +
        std::to_string(consecutive_warning_duration_s) + " seconds (Threshold " +
        std::to_string(debug_settings_.diagnostics_error_extrapolation) + ")",
      diagnostic_msgs::msg::DiagnosticStatus::ERROR};
  }

  return {
    "[WARN] Extrapolation time exceeds warning threshold " +
      std::to_string(debug_settings_.diagnostics_warn_extrapolation),
    diagnostic_msgs::msg::DiagnosticStatus::WARN};
}

TrackerDebugger::TimingCheckResult TrackerDebugger::determineOverallTimingStatus(
  bool no_published_trackers, const TimingCheckResult & delay_result,
  const TimingCheckResult & extrapolation_result)
{
  if (no_published_trackers) {
    return {
      "[OK] No objects currently being tracked (normal operation when no detections)",
      diagnostic_msgs::msg::DiagnosticStatus::OK};
  }

  const uint8_t max_level = std::max(delay_result.level, extrapolation_result.level);

  if (max_level == diagnostic_msgs::msg::DiagnosticStatus::OK) {
    return {"[OK] All timing parameters are within safe limits.", max_level};
  }

  // Determine base message based on max severity level
  static const std::unordered_map<uint8_t, std::string> level_messages = {
    {diagnostic_msgs::msg::DiagnosticStatus::WARN, "[WARN] Timing warning: "},
    {diagnostic_msgs::msg::DiagnosticStatus::ERROR, "[ERROR] Timing issue detected: "}};

  std::string message = level_messages.at(max_level);

  // Append specific issues
  if (delay_result.level == max_level) {
    message += "Detection delay exceeded threshold. ";
  }

  if (extrapolation_result.level == max_level) {
    message += (extrapolation_result.level == diagnostic_msgs::msg::DiagnosticStatus::ERROR)
                 ? "Extrapolation warning persisted for too long! "
                 : "Extrapolation time exceeded warning threshold. ";
  }

  return {message, max_level};
}

//// Time measurement functions
// hypha port: `checkAllTiming(DiagnosticStatusWrapper &)` of upstream, as a status message.
diagnostic_msgs::msg::DiagnosticStatus TrackerDebugger::diagnosticStatus()
{
  diagnostic_msgs::msg::DiagnosticStatus status;
  const auto add = [&status](const std::string & key, const std::string & value) {
    diagnostic_msgs::msg::KeyValue pair;
    pair.key = key;
    pair.value = value;
    status.values.push_back(pair);
  };

  // Check initialization status
  if (!is_initialized_) {
    add("Detection status", "Not initialized");
    status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message = "Measurement time is not set.";
    return status;
  }

  const double delay = pipeline_latency_ms_ / 1e3;  // [s]
  // Check if we have any published trackers
  const bool no_published_trackers = (diagnostic_values_.published_trackers_count == 0);

  // Check individual timing components
  const auto delay_result = checkDelayTiming(delay);
  const auto extrapolation_result =
    checkExtrapolationTiming(diagnostic_values_.min_extrapolation_time, clock_->now());
  // Determine overall status
  const auto overall_result =
    determineOverallTimingStatus(no_published_trackers, delay_result, extrapolation_result);

  add("Detection delay (s)", std::to_string(delay));
  add("Detection status", delay_result.message);
  add("Extrapolation time (s)", std::to_string(diagnostic_values_.min_extrapolation_time));
  add("Extrapolation status", extrapolation_result.message);
  // Set the overall status based on the worst condition
  status.level = overall_result.level;
  status.message = overall_result.message;
  return status;
}

void TrackerDebugger::startMeasurementTime(
  const rclcpp::Time & now, const rclcpp::Time & measurement_header_stamp)
{
  last_input_stamp_ = measurement_header_stamp;
  stamp_process_start_ = now;
  // initialize debug time stamps
  if (!is_initialized_) {
    stamp_publish_output_ = now;
    is_initialized_ = true;
  }
}

void TrackerDebugger::endMeasurementTime(const rclcpp::Time & now)
{
  stamp_process_end_ = now;
}

void TrackerDebugger::startPublishTime(const rclcpp::Time & now)
{
  stamp_publish_start_ = now;
}

void TrackerDebugger::endPublishTime(const rclcpp::Time & now, const rclcpp::Time &)
{
  // if the measurement time is not set, do not publish debug information
  if (!is_initialized_) return;

  // pipeline latency: time from sensor measurement to publish, used for 'checkDelay'
  pipeline_latency_ms_ = (now - last_input_stamp_).seconds() * 1e3;
  stamp_publish_output_ = now;
}

}  // namespace autoware::multi_object_tracker
