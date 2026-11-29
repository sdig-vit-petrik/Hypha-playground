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

#ifndef DEBUGGER__DEBUGGER_HPP_
#define DEBUGGER__DEBUGGER_HPP_

#include <rclcpp/rclcpp.hpp>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>

#include <cstddef>
#include <string>

namespace autoware::multi_object_tracker
{

// hypha port: upstream's debugger publishes the processing times, the tentative objects and the debug markers, and reports the timing
// through a diagnostic updater, all on the node. The node of the port has the outputs (the cycle's), so this class keeps what is of the
// core: the timestamps of the pipeline and the status of its timing (`diagnosticStatus`, the body of upstream's `checkAllTiming`).
// The processing times and the markers are not taken (UPSTREAM.md).

/**
 * @brief Debugger class for multi object tracker
 * @details This class measures the timing of the multi object tracker and judges it
 */
class TrackerDebugger
{
public:
  struct Settings
  {
    bool publish_tentative_objects = false;
    double diagnostics_warn_delay = 0.5;
    double diagnostics_error_delay = 1.0;
    double diagnostics_warn_extrapolation = 0.5;
    double diagnostics_error_extrapolation = 1.0;
  };

  TrackerDebugger(rclcpp::Logger logger, rclcpp::Clock::SharedPtr clock, const Settings & settings);

private:
  // Timing check utilities
  struct TimingCheckResult
  {
    std::string message;
    uint8_t level;
  };
  TimingCheckResult checkDelayTiming(double delay) const;
  TimingCheckResult checkExtrapolationTiming(
    double extrapolation_time, const rclcpp::Time & timestamp);
  static TimingCheckResult determineOverallTimingStatus(
    bool no_published_trackers, const TimingCheckResult & delay_result,
    const TimingCheckResult & extrapolation_result);
  const Settings debug_settings_;

  // Diagnostic values
  struct DiagnosticValues
  {
    double min_extrapolation_time = 0.0;
    size_t published_trackers_count = 0;
  } diagnostic_values_;

  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;

  // Time measurement
  bool is_initialized_ = false;
  double pipeline_latency_ms_ = 0.0;
  rclcpp::Time last_input_stamp_;
  rclcpp::Time stamp_process_start_;
  rclcpp::Time stamp_process_end_;
  rclcpp::Time stamp_publish_start_;
  rclcpp::Time stamp_publish_output_;
  rclcpp::Time last_non_warning_timestamp_;

public:
  // Single update method for all diagnostic values
  void updateDiagnosticValues(double min_extrapolation_time, size_t published_count);

  // Object publishing
  bool shouldPublishTentativeObjects() const { return debug_settings_.publish_tentative_objects; }

  // Time measurement
  void startMeasurementTime(
    const rclcpp::Time & now, const rclcpp::Time & measurement_header_stamp);
  void endMeasurementTime(const rclcpp::Time & now);
  void startPublishTime(const rclcpp::Time & now);
  void endPublishTime(const rclcpp::Time & now, const rclcpp::Time & object_time);
  // The status of the timing of the pipeline, with the values it was judged on.
  diagnostic_msgs::msg::DiagnosticStatus diagnosticStatus();
};

}  // namespace autoware::multi_object_tracker

#endif  // DEBUGGER__DEBUGGER_HPP_
