#pragma once

/// @file
/// EkfLocalizerNode: the EKF localizer of Autoware (autoware_ekf_localizer) as a cycle. It estimates the pose and the twist
/// of the vehicle with an extended Kalman filter on a unicycle model (x, y, yaw, yaw bias, vx, wz), with a delay-compensated
/// measurement update from a pose (a scan matcher, GNSS) and a twist (the gyro odometer), smoothed over a few steps, gated by
/// the delay and by the Mahalanobis distance, and publishes it with the diagnostics of its health.
/// - The cycle runs at `predict_frequency` (upstream's timer): each step takes in the measurements that arrived, updates the
///   filter at the time of the step, and sends the estimate.
/// - initialpose: Arrivals. The filter is set to the pose, brought into `pose_frame_id` with the latest transform.
/// - in_pose_with_covariance, in_twist_with_covariance: Arrivals, queued in the order they arrived.
/// - trigger_node_srv: a service that activates or deactivates the filter (std_srvs/SetBool), as request and reply topics
///   (ports/request_reply); it starts deactivated.
/// - ekf_pose, ekf_pose_with_covariance, ekf_odom, ekf_twist, ekf_twist_with_covariance, estimated_yaw_bias, ekf_biased_pose,
///   ekf_biased_pose_with_covariance, debug/processing_time_ms: the estimate. tf: `pose_frame_id` to `base_link`.
/// - diagnostics: the merged status of one update, and the time of the last pose and twist, every
///   `diagnostics_publish_frequency` and when the status gets worse.

#include <hypha/tf/transforms.h>
#include <hypha/hypha.h>

#include <autoware_internal_debug_msgs/Float64Stamped.h>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <geometry_msgs/TwistWithCovarianceStamped.h>
#include <nav_msgs/Odometry.h>
#include <std_srvs/SetBool.h>
#include <tf2_msgs/TFMessage.h>

#include "ekf_localizer.hpp"
#include "request_reply/request_reply.h"
#include "utils/hyper_parameters.hpp"

#include <autoware_utils_system/stop_watch.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace autoware_ekf_localizer {

class EkfLocalizerNode final : public hypha::CycleNode
{
  public:
    Arrivals<geometry_msgs::PoseWithCovarianceStamped>  initialpose{*this, "initialpose", perStep(4)};
    // The measurements of a step: a step that comes late (a busy host, a replay outside the lockstep) takes what arrived since the last one,
    // up to 32 of each (the maxDepth of the default policy; 0.32 s at 100 Hz, inside the delay the filter compensates: extend_state_step of 50 periods is 1 s); the core keeps
    // max_*_queue_size of them.
    Arrivals<geometry_msgs::PoseWithCovarianceStamped>  in_pose_with_covariance{*this, "in_pose_with_covariance", perStep(32)};
    Arrivals<geometry_msgs::TwistWithCovarianceStamped> in_twist_with_covariance{*this, "in_twist_with_covariance", perStep(32)};
    request_reply::Server<std_srvs::SetBool>            trigger_node{*this, "trigger_node_srv"};
    // The dynamic transforms come from `tf_topic` (default /tf). A system whose lookups are static or of one frame sets `tf_topic = ""`:
    // only /tf_static is read, so the node takes no part in the /tf it sends (the crop box's UPSTREAM.md).
    hypha::Transforms transforms{
        *this, hypha::tf::DEFAULT_CACHE,
        hypha::TransformTopics{.tf = hypha::config().optional<std::string>("tf_topic", std::string("/tf"))}};

    Output<geometry_msgs::PoseStamped>                       ekf_pose{*this, "ekf_pose"};
    Output<geometry_msgs::PoseWithCovarianceStamped>         ekf_pose_with_covariance{*this, "ekf_pose_with_covariance"};
    Output<nav_msgs::Odometry>                               ekf_odom{*this, "ekf_odom"};
    Output<geometry_msgs::TwistStamped>                      ekf_twist{*this, "ekf_twist"};
    Output<geometry_msgs::TwistWithCovarianceStamped>        ekf_twist_with_covariance{*this, "ekf_twist_with_covariance"};
    Output<autoware_internal_debug_msgs::Float64Stamped>     estimated_yaw_bias{*this, "estimated_yaw_bias"};
    Output<geometry_msgs::PoseStamped>                       ekf_biased_pose{*this, "ekf_biased_pose"};
    Output<geometry_msgs::PoseWithCovarianceStamped>         ekf_biased_pose_with_covariance{*this, "ekf_biased_pose_with_covariance"};
    Output<autoware_internal_debug_msgs::Float64Stamped>     processing_time{*this, "processing_time"};
    Output<diagnostic_msgs::DiagnosticArray>                 diagnostics{*this, "diagnostics"};
    Output<tf2_msgs::TFMessage>                              tf{*this, "tf"};

    /// Reads the parameters. @throws hypha::ConfigError for a value that is out of range or missing.
    EkfLocalizerNode();

    void setup(hypha::Node&) override;
    hypha::State step(const hypha::CycleTime& time) override;

  private:
    static autoware::ekf_localizer::HyperParameters readParameters();

    void callbackInitialPose(const geometry_msgs::PoseWithCovarianceStamped& message);
    void publishEstimateResult(const autoware::ekf_localizer::EKFUpdateResult& result);
    void updateDiagnostics(const std::vector<diagnostic_msgs::DiagnosticStatus>& statuses, const hypha::CycleTime& time);
    void publishDiagnostics(const hypha::CycleTime& time);

    const autoware::ekf_localizer::HyperParameters       params_;
    std::unique_ptr<autoware::ekf_localizer::EKFLocalizer> ekf_localizer_;

    // the merged status of the last update, as upstream keeps it between the update and the periodic publication
    diagnostic_msgs::DiagnosticStatus merged_diagnostic_status_;
    // the merged status as a hypha check, so that ~/state, hypha doctor and hypha_sovd see it (made in setup: it needs the node)
    std::optional<hypha::Check>       diagnostic_check_;
    int64_t                           merged_diagnostic_last_transition_ns_{0};
    int64_t                           last_pose_callback_time_ns_{0};
    int64_t                           last_twist_callback_time_ns_{0};
    int64_t                           last_diagnostics_published_ns_{0};
    bool                              diagnostics_published_{false};

    autoware_utils_system::StopWatch<std::chrono::milliseconds> stop_watch_;
    autoware_utils_system::StopWatch<std::chrono::milliseconds> stop_watch_timer_cb_;
};

}  // namespace autoware_ekf_localizer
