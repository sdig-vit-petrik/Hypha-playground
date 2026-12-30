#include <hypha/hypha.h>
#include <hypha/companions/node_state.h>

HYPHA_LOG_MODULE_INIT("multi_object_tracker")

#include "autoware_multi_object_tracker/multi_object_tracker_node.h"

#include "autoware/multi_object_tracker/types.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace autoware_multi_object_tracker {

namespace {

namespace constraints = hypha::constraints;
using namespace autoware::multi_object_tracker;  // NOLINT(build/namespaces)

rclcpp::Time rosTime(hypha::Time time)
{
    return rclcpp::Time(time.nanos(), RCL_ROS_TIME);
}

int64_t stampNanos(const hypha_msgs::RosTime& stamp)
{
    return static_cast<int64_t>(stamp.secs) * 1'000'000'000LL + static_cast<int64_t>(stamp.nsecs);
}

// upstream's parseTrackerType: strict string match, named by the parameter that holds it
TrackerType parseTrackerType(const std::string& name, const std::string& param_name)
{
    const auto tracker_type = toTrackerType(name);
    if (!tracker_type) {
        throw hypha::ConfigError(
            "Invalid tracker type: '" + name + "' in '" + param_name + "'. Strict string match is required.");
    }
    return *tracker_type;
}

std::string channelPort(size_t index)
{
    std::ostringstream name;
    name << "detection" << std::setfill('0') << std::setw(2) << (index + 1);
    return name.str();
}

}  // namespace

// The parameters of upstream's constructor (multi_object_tracker_node.cpp), by their names: the tables of the yaml groups are the tables
// of the parameter file. What differs is in config/autoware_multi_object_tracker.toml and in UPSTREAM.md.
MultiObjectTrackerParameters MultiObjectTrackerNode::readParameters()
{
    const hypha::ConfigView config = hypha::config();
    MultiObjectTrackerParameters params;

    params.publish_rate = config.required<double>("publish_rate", constraints::positive());  // [hz]
    params.world_frame_id = config.required<std::string>("world_frame_id", constraints::nonempty());
    params.ego_frame_id = config.required<std::string>("ego_frame_id", constraints::nonempty());
    params.enable_odometry_uncertainty = config.required<bool>("consider_odometry_uncertainty");
    try {
        params.ego_source = toEgoSource(config.required<std::string>("ego_source"));
        // object-export side: which timestamp the published tracks are predicted to
        params.delay_compensation = toDelayReference(config.required<std::string>("delay_compensation"));
    } catch (const std::invalid_argument& error) {
        throw hypha::ConfigError(error.what());
    }
    // publish-trigger side: false publishes on measurement, true publishes from the periodic timer
    params.publish_on_timer = config.required<bool>("publish_on_timer");
    params.publish_processing_time_detail = false;
    params.publish_merged_objects = config.required<bool>("publish_merged_objects");

    // the input channels: the entries of `[[input_channels]]`, in the order of the detection ports
    const hypha::ConfigList channels = config.list("input_channels");
    if (channels.size() == 0 || channels.size() > MAX_INPUT_CHANNELS) {
        throw hypha::ConfigError(
            "input_channels: 1 to " + std::to_string(MAX_INPUT_CHANNELS) + " entries are needed, there are "
            + std::to_string(channels.size()));
    }
    for (size_t i = 0; i < channels.size(); i++) {
        const hypha::ConfigView entry = channels.at(i);
        types::InputChannel input_channel_config;
        input_channel_config.index = static_cast<uint>(i);
        input_channel_config.is_enabled = true;
        const std::string channel = entry.required<std::string>("channel", constraints::nonempty());
        // required parameter, but can set a default value
        input_channel_config.is_spawn_enabled = entry.optional<bool>("can_spawn_new_tracker", true);
        // trust object existence probability
        input_channel_config.trust_existence_probability = entry.optional<bool>("can_trust_existence_probability", false);
        // trust object extension, size beyond the visible area
        input_channel_config.trust_extension = entry.optional<bool>("can_trust_extension", true);
        // trust object classification
        input_channel_config.trust_classification = entry.optional<bool>("can_trust_classification", true);
        // trust object orientation(yaw)
        input_channel_config.trust_orientation = entry.optional<bool>("can_trust_orientation", true);
        // association algorithm selection for this channel (default: "bev")
        const std::string associator_type = entry.optional<std::string>("associator_type", std::string("bev"));
        if (associator_type != "bev" && associator_type != "polar") {
            throw hypha::ConfigError(entry.name("associator_type") + ": 'bev' or 'polar', not '" + associator_type + "'");
        }
        input_channel_config.associator_type =
            associator_type == "polar" ? types::AssociationType::POLAR : types::AssociationType::BEV;
        // optional parameters
        input_channel_config.long_name = entry.optional<std::string>("name", channel);
        input_channel_config.short_name = entry.optional<std::string>("short_name", channel.substr(0, 3));
        params.input_channels_config.push_back(input_channel_config);
    }

    {
        // tracker_assignment: each explicit (shape, label) entry defines create and match.
        // Omitted combinations are not accepted: no tracker is created or matched.
        std::unordered_map<ShapeLabelKey, std::vector<TrackerType>, ShapeLabelKeyHash> association_assignment;
        for (const auto shape_type : ALL_SHAPE_TYPES) {
            const auto shape_name = types::toString(shape_type);
            for (const auto label : classes::trackedLabels()) {
                const auto label_name = classes::toString(label);

                const auto create_param = "tracker_assignment." + shape_name + "." + label_name + ".create";
                const auto create_str = config.optional<std::string>(create_param, std::string());
                if (create_str.empty()) {
                    continue;  // implicitly omitted: warn at runtime on first use
                }
                if (create_str == "null") {
                    params.creation_config.setExplicitNull(shape_type, label);
                    continue;
                }

                params.creation_config.setCreation(shape_type, label, parseTrackerType(create_str, create_param));

                const auto match_param = "tracker_assignment." + shape_name + "." + label_name + ".match";
                const auto match_names = config.optional<std::vector<std::string>>(match_param).value_or(std::vector<std::string>{});
                if (match_names.empty()) {
                    continue;
                }
                auto& trackers = association_assignment[{shape_type, label}];
                for (const auto& tracker_type_name : match_names) {
                    trackers.push_back(parseTrackerType(tracker_type_name, match_param));
                }
            }
        }

        // tracker_profiles: for each (tracker, shape, label) required by the match lists, load an explicit profile entry.
        // Missing entries refuse the start with a clear message.
        for (const auto& [shape_label, tracker_types] : association_assignment) {
            const auto& [shape, label] = shape_label;
            const auto shape_str = types::toString(shape);
            const auto label_str = classes::toString(label);
            for (const auto tracker_type : tracker_types) {
                const auto tracker_str = toString(tracker_type);
                const auto p = "tracker_profiles." + tracker_str + "." + shape_str + "." + label_str + ".";
                const auto d = config.optional<double>(p + "max_dist", std::numeric_limits<double>::quiet_NaN());
                if (std::isnan(d)) {
                    throw hypha::ConfigError(
                        "Missing tracker_profiles." + tracker_str + "." + shape_str + "." + label_str + " — required by tracker_assignment."
                        + shape_str + "." + label_str + ".match entry '" + tracker_str + "'");
                }
                params.association_config.setProfile(
                    shape, label, tracker_type,
                    {d * d, config.required<double>(p + "max_area"), config.required<double>(p + "min_area"),
                     config.required<double>(p + "min_iou")});
            }
        }

        if (params.association_config.association_params_map.empty()) {
            throw hypha::ConfigError("No tracker_assignment.match entries found: check the parameter file.");
        }

        params.association_config.buildMaxDistances();
    }

    // pruning parameters: tracker-pair redundancy thresholds per label-pair class
    params.tracker_overlap_manager_config.pedestrian_pair_min_iou = config.required<double>("pruning_pedestrian_pair_min_iou");
    params.tracker_overlap_manager_config.known_pair_min_iou = config.required<double>("pruning_known_pair_min_iou");
    params.tracker_overlap_manager_config.unknown_pair_min_giou = config.required<double>("pruning_unknown_pair_min_giou");
    params.tracker_overlap_manager_config.unknown_pair_max_gap = config.required<double>("pruning_unknown_pair_max_gap");
    // Per-tracker-type configuration (tracker_configs.<tracker>.<member>)
    params.tracker_configs.polygon_tracker.enable_velocity_estimation =
        config.required<bool>("tracker_configs.polygon_tracker.enable_velocity_estimation");
    for (const auto label : classes::trackedLabels()) {
        params.tracker_configs.polygon_tracker.enable_motion_output[label] =
            config.required<bool>("tracker_configs.polygon_tracker.enable_motion_output." + classes::toString(label));
    }
    params.tracker_configs.static_tracker.convert_polygon_to_bbox =
        config.required<bool>("tracker_configs.static_tracker.convert_polygon_to_bbox");

    // Set the unknown-unknown association GIoU threshold
    params.association_config.unknown_association_giou_threshold = config.required<double>("unknown_association_giou_threshold");

    // process parameters
    try {
        core::process_parameters(params);
    } catch (const std::runtime_error& error) {
        throw hypha::ConfigError(error.what());
    }
    return params;
}

TrackerDebugger::Settings MultiObjectTrackerNode::readDebugSettings()
{
    const hypha::ConfigView config = hypha::config();
    TrackerDebugger::Settings settings;
    settings.publish_tentative_objects = config.required<bool>("publish_tentative_objects");
    settings.diagnostics_warn_delay = config.required<double>("diagnostics_warn_delay");
    settings.diagnostics_error_delay = config.required<double>("diagnostics_error_delay");
    settings.diagnostics_warn_extrapolation = config.required<double>("diagnostics_warn_extrapolation");
    settings.diagnostics_error_extrapolation = config.required<double>("diagnostics_error_extrapolation");
    return settings;
}

MultiObjectTrackerNode::MultiObjectTrackerNode()
: params_(readParameters()),
  debug_settings_(readDebugSettings()),
  clock_(std::make_shared<rclcpp::Clock>(RCL_ROS_TIME)),
  channel_optimizer_timer_(hypha::Hz(params_.publish_rate)),
  // 10 times frequent for publish timing check
  publish_timer_(hypha::Hz(params_.publish_rate * 10.0)),
  diagnostic_updater_(diagnostics, hypha::config("node").optional<std::string>("name", std::string("multi_object_tracker")))
{
    for (size_t i = 0; i < params_.input_channels_config.size(); i++) {
        detections_.push_back(std::make_unique<Arrivals<Detections>>(*this, channelPort(i), perStep(DETECTIONS_PER_STEP)));
    }
    diagnostic_updater_.setHardwareID(hypha::config("node").optional<std::string>("name", std::string("multi_object_tracker")));
    diagnostic_updater_.setPeriod(0.1);
    diagnostic_updater_.add("Tracker Timing Diagnostics", this, &MultiObjectTrackerNode::diagnoseTiming);

    // the transforms of the odometry and the objects are the lookups of the transforms port, which never waits
    auto tf_buffer = std::make_shared<autoware::agnocast_wrapper::Buffer>(clock_);
    tf_buffer->setLookup([this](const std::string& target, const std::string& source, const std::optional<rclcpp::Time>& at)
                             -> std::optional<geometry_msgs::TransformStamped> {
        const auto found = at ? transforms.lookup(target, source, hypha::Time::fromNanos(at->nanoseconds()))
                              : transforms.lookupLatest(target, source);
        if (!found) {
            return std::nullopt;
        }
        return *found;
    });
    ////// Initialize state
    state_.init(params_, clock_, tf_buffer, nullptr);
    debugger_ = std::make_unique<TrackerDebugger>(rclcpp::get_logger("multi_object_tracker"), clock_, debug_settings_);
}

void MultiObjectTrackerNode::setup(hypha::Node&)
{
    // The ports that the file gives a topic are the parameters that ask for them: upstream created each with its parameter.
    if (params_.ego_source == EgoSource::ODOMETRY && !odometry.enabled()) {
        throw hypha::ConfigError("ego_source = \"odometry\" needs the topic of [ports.inputs.odometry]");
    }
    if (params_.publish_merged_objects != merged_objects.enabled()) {
        throw hypha::ConfigError("publish_merged_objects and the topic of [ports.outputs.merged_objects] go together");
    }
    if (debug_settings_.publish_tentative_objects != tentative_objects.enabled()) {
        throw hypha::ConfigError("publish_tentative_objects and the topic of [ports.outputs.tentative_objects] go together");
    }

    // Publish without a timer: a step is made by each detection (upstream's callbacks); with the timer, the cycle is the timer and each
    // step reads what arrived. Several triggers of different publishers stop a node under simulated time without the lockstep (the stamps
    // of a cycle's triggers must ascend across its ports): one detection channel is the usual case.
    if (params_.publish_on_timer) {
        this->setRate(hypha::Hz(params_.publish_rate * 10.0));
    } else {
        for (const auto& detection : detections_) {
            this->setTrigger(*detection);
        }
    }
}

hypha::State MultiObjectTrackerNode::step(const hypha::CycleTime& time)
{
    clock_->set(rosTime(time.now));

    // upstream's onChannelOptimizerTimer
    if (channel_optimizer_timer_.poll(time)) {
        state_.input_manager->optimizeChannelTimings(clock_->now());
    }

    // the odometry that arrived, for the lookups of this step
    for (const nav_msgs::Odometry& message : odometry.samples()) {
        state_.odometry->updateOdometryBuffer(message);
    }

    // the detections of this step, in the order of their stamps across the channels (upstream ran the callbacks in the order of arrival)
    struct Measurement
    {
        int64_t           stamp;
        size_t            channel;
        const Detections* message;
    };
    std::vector<Measurement> measurements;
    for (size_t channel = 0; channel < detections_.size(); channel++) {
        for (const Detections& message : detections_[channel]->samples()) {
            measurements.push_back({stampNanos(message.header.stamp), channel, &message});
        }
    }
    std::stable_sort(measurements.begin(), measurements.end(), [](const Measurement& a, const Measurement& b) {
        return a.stamp < b.stamp;
    });
    for (const Measurement& measurement : measurements) {
        onMeasurement(measurement.channel, *measurement.message);
    }

    // upstream's onTimer
    if (params_.publish_on_timer && publish_timer_.poll(time) && core::should_publish(clock_->now(), params_, state_)) {
        publish();
    }

    diagnostic_updater_.update(time.now);
    for (const auto& channel : detections_) {
        if (!channel->usable()) {
            return hypha::companions::stateOf(*channel, "set of detections of a channel");
        }
    }
    return hypha::ready();
}

void MultiObjectTrackerNode::onMeasurement(size_t channel, const Detections& message)
{
    const rclcpp::Time current_time = clock_->now();
    const auto result = core::process_measurement(channel, &message, current_time, state_, *debugger_);

    if (!result.has_objects) {
        return;
    }

    if (result.should_process) {
        processObjects();
    }
}

void MultiObjectTrackerNode::processObjects()
{
    const rclcpp::Time current_time = clock_->now();

    // Process objects batch (this will get objects internally and handle debug timing)
    const auto result = core::process_objects_batch(current_time, params_, state_, *debugger_, rclcpp::get_logger("multi_object_tracker"));

    // Publish without delay compensation
    if (result.should_publish) {
        publish();
    }
}

void MultiObjectTrackerNode::publish()
{
    const rclcpp::Time current_time = clock_->now();
    const rclcpp::Time last_tracker_time = state_.last_tracker_time;
    debugger_->startPublishTime(current_time);
    const auto publishing_data =
        core::prepare_publishing_data(current_time, params_, state_, rclcpp::get_logger("multi_object_tracker"));
    objects.send(publishing_data.tracked_objects);

    debugger_->endPublishTime(clock_->now(), last_tracker_time);

    publishOptional(publishing_data.object_time, publishing_data.tracked_objects_size);
}

void MultiObjectTrackerNode::publishOptional(const rclcpp::Time& object_time, size_t tracked_objects_size)
{
    const auto optional_data = core::prepare_optional_publishing_data(
        object_time, params_, state_, *debugger_, rclcpp::get_logger("multi_object_tracker"));

    // Publish merged objects
    if (optional_data.merged_objects) {
        merged_objects.send(*optional_data.merged_objects);
    }

    // Update the diagnostic values
    debugger_->updateDiagnosticValues(optional_data.min_extrapolation_time, tracked_objects_size);

    // Publish tentative objects
    if (optional_data.tentative_objects) {
        tentative_objects.send(*optional_data.tentative_objects);
    }
}

void MultiObjectTrackerNode::diagnoseTiming(hypha::DiagnosticStatusWrapper& status)
{
    const diagnostic_msgs::DiagnosticStatus timing = debugger_->diagnosticStatus();
    for (const diagnostic_msgs::KeyValue& value : timing.values) {
        status.add(value.key, value.value);
    }
    status.summary(timing.level, timing.message);
}

}  // namespace autoware_multi_object_tracker
