#include <hypha/hypha.h>

HYPHA_LOG_MODULE_INIT("ekf_localizer")

#include "autoware_ekf_localizer/ekf_localizer_node.h"

#include "utils/diagnostics.hpp"
#include "utils/string.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace autoware_ekf_localizer {

namespace {

namespace constraints = hypha::constraints;
using autoware::ekf_localizer::EKFUpdateResult;
using autoware::ekf_localizer::HyperParameters;

size_t count(const hypha::ConfigView& table, const char* key)
{
    return static_cast<size_t>(table.required<int64_t>(key, constraints::range(0, 1'000'000)));
}

int64_t stampNanos(const hypha_msgs::RosTime& stamp)
{
    return rclcpp::Time(stamp).nanoseconds();
}

}  // namespace

// load_hyper_parameters of upstream's hyper_parameters.cpp: the same parameters by the same names, as the keys of the
// tables the yaml groups them in.
HyperParameters EkfLocalizerNode::readParameters()
{
    HyperParameters p;
    const auto node = hypha::config("node");
    p.show_debug_info = node.required<bool>("show_debug_info");
    p.ekf_rate = node.required<double>("predict_frequency", constraints::positive());
    p.ekf_dt = 1.0 / std::max(p.ekf_rate, 0.1);
    p.tf_rate_ = node.required<double>("tf_rate");
    p.enable_yaw_bias_estimation = node.required<bool>("enable_yaw_bias_estimation");
    p.extend_state_step = count(node, "extend_state_step");
    p.pose_frame_id = hypha::config("misc").required<std::string>("pose_frame_id", constraints::nonempty());

    const auto pose = hypha::config("pose_measurement");
    p.pose_additional_delay = pose.required<double>("pose_additional_delay");
    p.pose_gate_dist = pose.required<double>("pose_gate_dist", constraints::positive());
    p.pose_smoothing_steps = count(pose, "pose_smoothing_steps");
    p.max_pose_queue_size = count(pose, "max_pose_queue_size");

    const auto twist = hypha::config("twist_measurement");
    p.twist_additional_delay = twist.required<double>("twist_additional_delay");
    p.twist_gate_dist = twist.required<double>("twist_gate_dist", constraints::positive());
    p.twist_smoothing_steps = count(twist, "twist_smoothing_steps");
    p.max_twist_queue_size = count(twist, "max_twist_queue_size");

    const auto noise = hypha::config("process_noise");
    p.proc_stddev_vx_c = noise.required<double>("proc_stddev_vx_c");
    p.proc_stddev_wz_c = noise.required<double>("proc_stddev_wz_c");
    p.proc_stddev_yaw_c = noise.required<double>("proc_stddev_yaw_c");

    const auto simple = hypha::config("simple_1d_filter_parameters");
    p.z_filter_proc_dev = simple.required<double>("z_filter_proc_dev");
    p.roll_filter_proc_dev = simple.required<double>("roll_filter_proc_dev");
    p.pitch_filter_proc_dev = simple.required<double>("pitch_filter_proc_dev");

    const auto diagnostics = hypha::config("diagnostics");
    p.pose_no_update_count_threshold_warn = count(diagnostics, "pose_no_update_count_threshold_warn");
    p.pose_no_update_count_threshold_error = count(diagnostics, "pose_no_update_count_threshold_error");
    p.twist_no_update_count_threshold_warn = count(diagnostics, "twist_no_update_count_threshold_warn");
    p.twist_no_update_count_threshold_error = count(diagnostics, "twist_no_update_count_threshold_error");
    p.ellipse_scale = diagnostics.required<double>("ellipse_scale");
    p.error_ellipse_size = diagnostics.required<double>("error_ellipse_size");
    p.warn_ellipse_size = diagnostics.required<double>("warn_ellipse_size");
    p.error_ellipse_size_lateral_direction = diagnostics.required<double>("error_ellipse_size_lateral_direction");
    p.warn_ellipse_size_lateral_direction = diagnostics.required<double>("warn_ellipse_size_lateral_direction");
    p.diagnostics_publish_frequency = diagnostics.required<double>("diagnostics_publish_frequency", constraints::positive());
    p.diagnostics_publish_period = 1.0 / p.diagnostics_publish_frequency;

    p.threshold_observable_velocity_mps = hypha::config("misc").required<double>("threshold_observable_velocity_mps");
    return p;
}

EkfLocalizerNode::EkfLocalizerNode()
: params_(readParameters()),
  ekf_localizer_(std::make_unique<autoware::ekf_localizer::EKFLocalizer>(params_))
{
    merged_diagnostic_status_.level = diagnostic_msgs::DiagnosticStatus::OK;
    merged_diagnostic_status_.message = "OK";
}

void EkfLocalizerNode::setup(hypha::Node&)
{
    // upstream's timer_control_: the period of the filter
    this->setRate(hypha::Hz(params_.ekf_rate));
    // set in each step (updateDiagnostics); 1 s of the node clock without one is STALE
    diagnostic_check_.emplace("localization/ekf", "EKF localizer diagnostics", hypha::silence(hypha::Duration::fromSeconds(1.0)));
}

// callback_initial_pose
void EkfLocalizerNode::callbackInitialPose(const geometry_msgs::PoseWithCovarianceStamped& message)
{
    // get_transform_from_tf: the latest transform of the frame of the pose in pose_frame_id; the identity (what a message of
    // ROS 2 holds before it is set) when there is none
    geometry_msgs::TransformStamped transform;
    transform.transform.rotation.w = 1.0;
    const auto found = transforms.lookupLatest(
        autoware::ekf_localizer::erase_leading_slash(params_.pose_frame_id),
        autoware::ekf_localizer::erase_leading_slash(message.header.frame_id));
    if (found) {
        transform = *found;
    } else {
        HYPHA_LOG_WARN("{}", hypha::name(found.error()));
        HYPHA_LOG_ERROR("[EKF] TF transform failed. parent = {}, child = {}", params_.pose_frame_id, message.header.frame_id);
    }
    ekf_localizer_->initialize(message, transform);
}

// timer_callback, after the callbacks of the subscriptions and the service
hypha::State EkfLocalizerNode::step(const hypha::CycleTime& time)
{
    for (auto& request : trigger_node.requests()) {
        ekf_localizer_->activate((*request).data);
        std_srvs::SetBool::Response response;
        response.success = true;
        request.reply(response);
    }
    for (const geometry_msgs::PoseWithCovarianceStamped& message : initialpose.samples()) {
        callbackInitialPose(message);
    }
    // callback_pose_with_covariance, callback_twist_with_covariance
    for (const geometry_msgs::PoseWithCovarianceStamped& message : in_pose_with_covariance.samples()) {
        ekf_localizer_->push_pose(std::make_shared<geometry_msgs::PoseWithCovarianceStamped>(message));
        last_pose_callback_time_ns_ = stampNanos(message.header.stamp);
    }
    for (const geometry_msgs::TwistWithCovarianceStamped& message : in_twist_with_covariance.samples()) {
        ekf_localizer_->push_twist(std::make_shared<geometry_msgs::TwistWithCovarianceStamped>(message));
        last_twist_callback_time_ns_ = stampNanos(message.header.stamp);
    }

    stop_watch_timer_cb_.tic();
    const rclcpp::Time current_time(time.stamp);
    stop_watch_.tic();
    auto update_result = ekf_localizer_->update_step(current_time);

    // Log all warnings & debug logs
    for (const auto& warning : update_result.warnings) {
        if (warning.throttle_ms > 0) {
            HYPHA_LOG_WARN_THROTTLE(warning.throttle_ms / 1000.0, "{}", warning.text);
        } else {
            HYPHA_LOG_WARN("{}", warning.text);
        }
    }

    // Initialize diagnostic status array to collect diagnostics during processing
    std::vector<diagnostic_msgs::DiagnosticStatus> diag_status_array;

    // Check process activation status
    diag_status_array.push_back(autoware::ekf_localizer::check_process_activated(update_result.is_activated));
    if (!update_result.is_activated) {
        HYPHA_LOG_WARN_THROTTLE(2.0, "The node is not activated. Provide initial pose to pose_initializer");
        // Update diagnostics before early return to ensure current status is latched
        updateDiagnostics(diag_status_array, time);
        return hypha::waiting("not activated: no initial pose from pose_initializer yet");
    }

    // Check initial pose status
    diag_status_array.push_back(autoware::ekf_localizer::check_set_initialpose(update_result.is_set_initialpose));
    if (!update_result.is_set_initialpose) {
        HYPHA_LOG_WARN_THROTTLE(2.0, "Initial pose is not set. Provide initial pose to pose_initializer");
        updateDiagnostics(diag_status_array, time);
        return hypha::waiting("no initial pose yet");
    }

    if (params_.show_debug_info) {
        HYPHA_LOG_INFO("========================= timer called =========================");
        for (const auto& debug_log : update_result.debug_logs) {
            HYPHA_LOG_INFO("{}", debug_log);
        }
        HYPHA_LOG_INFO("[EKF] update_step calc time = {:f} [ms]", stop_watch_.toc());
    }

    using namespace autoware::ekf_localizer;
    // Add pose-related diagnostics after pose processing
    diag_status_array.push_back(check_measurement_updated(
        "pose", update_result.pose_diag_info.no_update_count, params_.pose_no_update_count_threshold_warn,
        params_.pose_no_update_count_threshold_error));
    diag_status_array.push_back(check_measurement_queue_size("pose", update_result.pose_diag_info.queue_size));
    diag_status_array.push_back(check_measurement_delay_gate(
        "pose", update_result.pose_diag_info.is_passed_delay_gate, update_result.pose_diag_info.delay_time,
        update_result.pose_diag_info.delay_time_threshold));
    diag_status_array.push_back(check_measurement_mahalanobis_gate(
        "pose", update_result.pose_diag_info.is_passed_mahalanobis_gate, update_result.pose_diag_info.mahalanobis_distance,
        params_.pose_gate_dist));

    // Add twist-related diagnostics after twist processing
    diag_status_array.push_back(check_measurement_updated(
        "twist", update_result.twist_diag_info.no_update_count, params_.twist_no_update_count_threshold_warn,
        params_.twist_no_update_count_threshold_error));
    diag_status_array.push_back(check_measurement_queue_size("twist", update_result.twist_diag_info.queue_size));
    diag_status_array.push_back(check_measurement_delay_gate(
        "twist", update_result.twist_diag_info.is_passed_delay_gate, update_result.twist_diag_info.delay_time,
        update_result.twist_diag_info.delay_time_threshold));
    diag_status_array.push_back(check_measurement_mahalanobis_gate(
        "twist", update_result.twist_diag_info.is_passed_mahalanobis_gate, update_result.twist_diag_info.mahalanobis_distance,
        params_.twist_gate_dist));

    diag_status_array.push_back(check_covariance_ellipse(
        "cov_ellipse_long_axis", update_result.ellipse_long_radius, params_.warn_ellipse_size, params_.error_ellipse_size));
    diag_status_array.push_back(check_covariance_ellipse(
        "cov_ellipse_lateral_direction", update_result.ellipse_size_lateral_direction,
        params_.warn_ellipse_size_lateral_direction, params_.error_ellipse_size_lateral_direction));

    /* publish ekf result */
    publishEstimateResult(update_result);

    /* Latch merged diagnostics every EKF cycle; publishing is periodic, plus when the severity increases. */
    updateDiagnostics(diag_status_array, time);

    /* publish processing time */
    autoware_internal_debug_msgs::Float64Stamped processing;
    processing.stamp = time.stamp;
    processing.data = stop_watch_timer_cb_.toc();
    processing_time.send(processing);
    return hypha::ready();
}

// publish_estimate_result
void EkfLocalizerNode::publishEstimateResult(const EKFUpdateResult& result)
{
    ekf_pose.send(result.pose);
    ekf_biased_pose.send(result.biased_pose);
    ekf_pose_with_covariance.send(result.pose_cov);
    ekf_biased_pose_with_covariance.send(result.biased_pose_cov);
    ekf_twist.send(result.twist);
    ekf_twist_with_covariance.send(result.twist_cov);
    estimated_yaw_bias.send(result.yaw_bias_msg);
    ekf_odom.send(result.odom);

    /* publish tf: autoware_utils_geometry::pose2transform(result.pose, "base_link") */
    geometry_msgs::TransformStamped transform_stamped;
    transform_stamped.header = result.pose.header;
    transform_stamped.child_frame_id = "base_link";
    transform_stamped.transform.translation.x = result.pose.pose.position.x;
    transform_stamped.transform.translation.y = result.pose.pose.position.y;
    transform_stamped.transform.translation.z = result.pose.pose.position.z;
    transform_stamped.transform.rotation = result.pose.pose.orientation;
    tf2_msgs::TFMessage message;
    message.transforms.push_back(transform_stamped);
    tf.send(message);
}

void EkfLocalizerNode::publishDiagnostics(const hypha::CycleTime& time)
{
    const std::string node_name = "ekf_localizer";
    const std::string main_name = "localization: " + node_name;
    const std::string pose_name = main_name + ": callback_pose";
    const std::string twist_name = main_name + ": callback_twist";

    diagnostic_msgs::DiagnosticStatus main_st = merged_diagnostic_status_;
    main_st.name = main_name;
    main_st.hardware_id = node_name;

    diagnostic_msgs::DiagnosticStatus pose_st;
    pose_st.name = pose_name;
    pose_st.hardware_id = node_name;
    pose_st.level = diagnostic_msgs::DiagnosticStatus::OK;
    pose_st.message = "OK";
    {
        diagnostic_msgs::KeyValue kv;
        kv.key = "topic_time_stamp";
        kv.value = std::to_string(last_pose_callback_time_ns_);
        pose_st.values.push_back(kv);
    }

    diagnostic_msgs::DiagnosticStatus twist_st;
    twist_st.name = twist_name;
    twist_st.hardware_id = node_name;
    twist_st.level = diagnostic_msgs::DiagnosticStatus::OK;
    twist_st.message = "OK";
    {
        diagnostic_msgs::KeyValue kv;
        kv.key = "topic_time_stamp";
        kv.value = std::to_string(last_twist_callback_time_ns_);
        twist_st.values.push_back(kv);
    }

    diagnostic_msgs::DiagnosticArray message;
    message.header.stamp = time.stamp;
    message.status.push_back(main_st);
    message.status.push_back(pose_st);
    message.status.push_back(twist_st);
    diagnostics.send(message);
    last_diagnostics_published_ns_ = time.now.nanos();
    diagnostics_published_ = true;
}

void EkfLocalizerNode::updateDiagnostics(const std::vector<diagnostic_msgs::DiagnosticStatus>& diag_status_array,
                                         const hypha::CycleTime& time)
{
    const uint8_t level_before = merged_diagnostic_status_.level;
    const diagnostic_msgs::DiagnosticStatus diag_merged_status = autoware::ekf_localizer::merge_diagnostic_status(diag_status_array);
    const uint8_t level_merged = diag_merged_status.level;

    // merged_diagnostic_status_ always tracks merge: ERROR->WARN when merge worst is WARN, ERROR/WARN->OK when merge is all
    // OK, same level refreshes message/values.
    merged_diagnostic_status_ = diag_merged_status;
    switch (level_merged) {
        case diagnostic_msgs::DiagnosticStatus::OK: diagnostic_check_->ok(diag_merged_status.message); break;
        case diagnostic_msgs::DiagnosticStatus::WARN: diagnostic_check_->warn(diag_merged_status.message); break;
        default: diagnostic_check_->error(diag_merged_status.message); break;
    }

    // last_transition_time: any level change; immediate publish below: severity increase only
    if (level_merged != level_before) {
        merged_diagnostic_last_transition_ns_ = stampNanos(time.stamp);
    }

    // Remove transition timestamp keys if present (re-added below when we have a stored time)
    merged_diagnostic_status_.values.erase(
        std::remove_if(merged_diagnostic_status_.values.begin(), merged_diagnostic_status_.values.end(),
                       [](const diagnostic_msgs::KeyValue& kv) { return kv.key == "last_level_transition_timestamp"; }),
        merged_diagnostic_status_.values.end());
    if (merged_diagnostic_last_transition_ns_ != 0) {
        diagnostic_msgs::KeyValue transition_ts;
        transition_ts.key = "last_level_transition_timestamp";
        transition_ts.value = std::to_string(merged_diagnostic_last_transition_ns_);
        merged_diagnostic_status_.values.push_back(transition_ts);
    }

    // upstream's diagnostics_publish_timer_: every diagnostics_publish_period; and at once when the severity increases
    const bool due = !diagnostics_published_ ||
        static_cast<double>(time.now.nanos() - last_diagnostics_published_ns_) * 1e-9 >= params_.diagnostics_publish_period;
    if (level_merged > level_before || due) {
        publishDiagnostics(time);
    }
}

}  // namespace autoware_ekf_localizer
