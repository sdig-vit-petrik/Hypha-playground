#include <hypha/hypha.h>
#include <hypha/companions/node_state.h>

HYPHA_LOG_MODULE_INIT("concatenate_and_time_sync")

#include "autoware_concatenate_and_time_sync/concatenate_and_time_sync_node.h"

#include "autoware/pointcloud_preprocessor/concatenate_data/collector_info.hpp"
#include "autoware/pointcloud_preprocessor/concatenate_data/concatenation_diagnostics.hpp"
#include "autoware/pointcloud_preprocessor/utility/memory.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <optional>
#include <utility>

namespace autoware_concatenate_and_time_sync {

namespace {

namespace constraints = hypha::constraints;
using namespace autoware::pointcloud_preprocessor;

double toSeconds(const hypha_msgs::RosTime& stamp)
{
    return static_cast<double>(stamp.secs) + static_cast<double>(stamp.nsecs) * 1e-9;
}

// The matching strategy of the file, as upstream's parse_matching_strategy reads it.
MatchingStrategyType strategyOfFile()
{
    const std::string type = hypha::config("matching_strategy").required<std::string>("type", constraints::nonempty());
    try {
        return parse_matching_strategy(type);
    } catch (const std::exception& refused) {
        // a value of the file that is not one of the two, as the others of it: a refused configuration
        throw hypha::ConfigError(std::string("hypha: ") + refused.what());
    }
}

}  // namespace

ConcatenateAndTimeSyncNode::CloudInput::CloudInput(hypha::Cycle& cycle, const std::string& name, uint32_t queue_size,
                                                   std::optional<uint64_t> cloud_max_bytes)
: name(name), port(cycle, name, hypha::perStep(queue_size))
{
    if (cloud_max_bytes) {
        synchronized.emplace(cycle, name + "_synchronized", hypha::perStep(queue_size),
                             hypha::maxPayloadDynamic(*cloud_max_bytes));
    }
}

// The parameters of the constructor of the node (concatenate_and_time_sync_node.ipp), by their names; `input_topics` is
// `input_names`, the tables of the ports (UPSTREAM.md).
ConcatenateAndTimeSyncNode::ConcatenateAndTimeSyncNode()
: output(*this, "output", hypha::perStep(hypha::config().required<uint32_t>("max_queue_size", constraints::range(1, 3))),
         hypha::maxPayloadDynamic(hypha::config().required<uint64_t>("cloud_max_bytes", constraints::range(1, 1 << 30)))),
  input_names_(hypha::config().required<std::vector<std::string>>("input_names")),
  output_frame_(hypha::config().required<std::string>("output_frame", constraints::nonempty())),
  diagnostic_name_(hypha::config("node").optional<std::string>("name", std::string("concatenate_and_time_sync"))),
  timeout_sec_(hypha::config().required<double>("timeout_sec", constraints::positive())),
  rosbag_length_(hypha::config().required<double>("rosbag_length", constraints::positive())),
  is_motion_compensated_(hypha::config().required<bool>("is_motion_compensated")),
  publish_synchronized_pointcloud_(hypha::config().required<bool>("publish_synchronized_pointcloud")),
  publish_previous_but_late_pointcloud_(hypha::config().required<bool>("publish_previous_but_late_pointcloud")),
  matching_strategy_(strategyOfFile())
{
    if (input_names_.empty()) {
        throw hypha::ConfigError("hypha: input_names is empty: need at least two clouds to concatenate");
    }
    if (input_names_.size() == 1) {
        throw hypha::ConfigError("hypha: input_names has one name: need at least two clouds to concatenate");
    }

    if (matching_strategy_ == MatchingStrategyType::advanced) {
        const auto strategy = hypha::config("matching_strategy");
        policy_ = std::make_unique<AdvancedMatchingPolicy>(
            input_names_, strategy.required<std::vector<double>>("lidar_timestamp_offsets"),
            strategy.required<std::vector<double>>("lidar_timestamp_noise_window"));
    } else {
        policy_ = std::make_unique<NaiveMatchingPolicy>();
    }

    const uint32_t queue_size = hypha::config().required<uint32_t>("max_queue_size", constraints::range(1, 3));
    const std::optional<uint64_t> synchronized_bytes =
        publish_synchronized_pointcloud_
            ? std::optional<uint64_t>(hypha::config().required<uint64_t>("cloud_max_bytes", constraints::range(1, 1 << 30)))
            : std::nullopt;
    for (const std::string& name : input_names_) {
        inputs_.emplace_back(*this, name, queue_size, synchronized_bytes);
    }

    // the input of the motion: a twist or an odometry, as upstream's input_twist_topic_type
    if (is_motion_compensated_) {
        const std::string type = hypha::config().required<std::string>("input_twist_topic_type", constraints::nonempty());
        if (type == "twist") {
            twist_.emplace(*this, "twist", hypha::perStep(32));
        } else if (type == "odom") {
            odom_.emplace(*this, "odom", hypha::perStep(32));
        } else {
            throw hypha::ConfigError("hypha: input_twist_topic_type is invalid: " + type);
        }
    }

    handler_ = std::make_unique<CombineCloudHandler<PointCloud2>>(
        input_names_, output_frame_, is_motion_compensated_, publish_synchronized_pointcloud_,
        hypha::config().required<bool>("keep_input_frame_in_synchronized_pointcloud"), matching_strategy_);

    collectors_.reserve(kCollectors);
    for (size_t i = 0; i < kCollectors; ++i) {
        collectors_.emplace_back(input_names_.size(), timeout_sec_);
    }
    group_started_.assign(kCollectors, 0.0);
}

void ConcatenateAndTimeSyncNode::setup(hypha::Node&)
{
    for (const CloudInput& input : inputs_) {
        this->setTrigger(input.port);
    }
}

hypha::State ConcatenateAndTimeSyncNode::step(const hypha::CycleTime& time)
{
    step_started_ = std::chrono::steady_clock::now();
    const double now = static_cast<double>(time.now.nanos()) * 1e-9;

    // the motion first: a cloud of this step is compensated with it (upstream: the callbacks of the twist ran as they came)
    if (twist_) {
        for (const auto& sample : twist_->samples()) {
            handler_->process_twist(std::make_shared<const geometry_msgs::TwistWithCovarianceStamped>(sample));
        }
    }
    if (odom_) {
        for (const auto& sample : odom_->samples()) {
            handler_->process_odometry(std::make_shared<const nav_msgs::Odometry>(sample));
        }
    }

    // a group that has waited `timeout_sec` is sent before the next cloud is matched (upstream: the timer of its collector)
    for (Collector& collector : collectors_) {
        if (collector.is_timed_out(now)) {
            this->concatenate(collector, now);
        }
    }

    for (const CloudInput& input : inputs_) {
        for (const PointCloud2ConstPtr& cloud : input.port.samples()) {
            this->cloudCallback(input.name, cloud, now);
        }
    }

    // The next step comes when the oldest group still waiting has waited `timeout_sec`, also if no cloud comes (upstream: the timer
    // of its collector). 1 µs after it, so that the step's clock, a whole number of nanoseconds, has passed it.
    std::optional<double> due;
    for (size_t index = 0; index < collectors_.size(); ++index) {
        if (collectors_[index].status() == CollectorStatus::Processing) {
            const double at = group_started_[index] + timeout_sec_;
            due = due ? std::min(*due, at) : at;
        }
    }
    if (due) {
        this->setDeadline(hypha::Time::fromNanos(std::llround((*due + 1e-6) * 1e9)));
    } else {
        this->clearDeadline();
    }
    for (const CloudInput& input : inputs_) {
        if (!input.port.usable()) {
            return hypha::companions::stateOf(input.port, input.name);
        }
    }
    return hypha::ready();
}

void ConcatenateAndTimeSyncNode::cloudCallback(const std::string& topic, const PointCloud2ConstPtr& cloud, double arrival_time)
{
    if (!utils::is_data_layout_compatible_with_point_xyzirc(cloud->fields)) {
        HYPHA_LOG_ERROR("The pointcloud layout is not compatible with PointXYZIRC. Aborting");
        if (utils::is_data_layout_compatible_with_point_xyzi(cloud->fields)) {
            HYPHA_LOG_ERROR("The pointcloud layout is compatible with PointXYZI. You may be using legacy code/data");
        }
        return;
    }

    if (cloud->width * cloud->height == 0) {
        HYPHA_LOG_WARN_THROTTLE(1.0, "Empty sensor points!");
    }

    if (cloud->header.frame_id != output_frame_) {
        const auto found = transforms.lookup(output_frame_, cloud->header.frame_id, hypha::Time::fromNanos(
            static_cast<int64_t>(cloud->header.stamp.secs) * 1'000'000'000LL + cloud->header.stamp.nsecs));
        if (found && !handler_->set_transform(*found)) {
            HYPHA_LOG_ERROR_THROTTLE(10.0, "Ignored a transform from '{}' into '{}', which is not the output frame '{}'.",
                                     found->child_frame_id, found->header.frame_id, output_frame_);
        }
    }

    Collector& selected = this->selectCollector(topic, cloud, arrival_time);
    // A cloud that completes its group is concatenated in this step, where it is read in place. One that has to wait for the others
    // outlives the step, held on purpose (hypha::keep): the cycle copies its bytes when the step returns, without a warning.
    const bool completes = !selected.has_topic(topic) && selected.topic_to_cloud_map().size() + 1 == selected.num_of_clouds();
    const CollectorAddResult added = selected.add(topic, completes ? cloud : hypha::keep(cloud), arrival_time);
    if (added.started) {
        group_started_[static_cast<size_t>(&selected - collectors_.data())] = arrival_time;
    }
    if (added.duplicate_topic) {
        // Shouldn't happen if the parameter 'lidar_timestamp_noise_window' is set correctly.
        HYPHA_LOG_WARN_THROTTLE(10.0, "Topic '{}' already exists in the collector. Check the timestamp of the pointcloud.", topic);
    }
    if (added.ready_to_concatenate) {
        this->concatenate(selected, arrival_time);
    }
}

// upstream's CollectorMatcher: the collector that the cloud joins, or a free one (an idle one, else the oldest group, which is
// reset) that its reference time is set to.
ConcatenateAndTimeSyncNode::Collector& ConcatenateAndTimeSyncNode::selectCollector(const std::string& topic,
                                                                                    const PointCloud2ConstPtr& cloud,
                                                                                    double arrival_time)
{
    IncomingCloudInfo incoming;
    incoming.topic_name = topic;
    incoming.cloud_timestamp = toSeconds(cloud->header.stamp);
    incoming.cloud_arrival_time = arrival_time;

    std::vector<CandidateCollectorState> states;
    std::vector<Collector*> candidates;
    for (Collector& collector : collectors_) {
        const auto info = collector.get_info();
        if (const auto advanced = std::dynamic_pointer_cast<AdvancedCollectorInfo>(info)) {
            states.push_back({advanced->timestamp, advanced->noise_window, collector.has_topic(topic)});
        } else if (const auto naive = std::dynamic_pointer_cast<NaiveCollectorInfo>(info)) {
            states.push_back({naive->timestamp, 0.0, collector.has_topic(topic)});
        } else {
            continue;
        }
        candidates.push_back(&collector);
    }

    Collector* selected = nullptr;
    if (const auto matched = policy_->match(states, incoming)) {
        selected = candidates[*matched];
    }
    if (selected != nullptr) {
        return *selected;
    }

    // no group for this cloud: reuse a collector that is idle
    const auto idle = std::find_if(collectors_.begin(), collectors_.end(),
                                   [](const Collector& collector) { return collector.status() == CollectorStatus::Idle; });
    if (idle != collectors_.end()) {
        selected = &*idle;
    } else {
        // else reset the group of the oldest reference time
        Collector* oldest = nullptr;
        double oldest_timestamp = std::numeric_limits<double>::max();
        for (Collector& collector : collectors_) {
            if (collector.status() != CollectorStatus::Processing) {
                continue;
            }
            const auto info = collector.get_info();
            double timestamp = std::numeric_limits<double>::max();
            if (const auto naive = std::dynamic_pointer_cast<NaiveCollectorInfo>(info)) {
                timestamp = naive->timestamp;
            } else if (const auto advanced = std::dynamic_pointer_cast<AdvancedCollectorInfo>(info)) {
                timestamp = advanced->timestamp;
            } else {
                continue;
            }
            if (timestamp < oldest_timestamp) {
                oldest_timestamp = timestamp;
                oldest = &collector;
            }
        }
        if (oldest == nullptr) {
            // upstream: "No available CloudCollector in IDLE state." and the cloud is lost; every collector is Finished only
            // between a concatenation and the reset above, so this is not reached
            throw std::logic_error("hypha: concatenate_and_time_sync: no collector for a cloud");
        }
        HYPHA_LOG_WARN_THROTTLE(1.0, "Reset the oldest collector because the number of processing collectors is equal to the limit of ({}).",
                                kCollectors);
        oldest->reset();
        selected = oldest;
    }

    const MatchingReference reference = policy_->reference_for(incoming);
    if (matching_strategy_ == MatchingStrategyType::advanced) {
        selected->set_info(std::make_shared<AdvancedCollectorInfo>(reference.reference_time, reference.noise_window));
    } else {
        selected->set_info(std::make_shared<NaiveCollectorInfo>(reference.reference_time));
    }
    return *selected;
}

void ConcatenateAndTimeSyncNode::concatenate(Collector& collector, double now_sec)
{
    auto clouds = collector.topic_to_cloud_map();
    this->publishClouds(handler_->combine_pointclouds(clouds, collector.get_info()), collector.get_info(), now_sec);
    // upstream: allocate_pointclouds() here, a no-op for the PointCloud2 handler, and the group is Finished until the next cloud
    // resets it (manage_collector_list). The group is free here, so that no cloud of it is held past the step; a cloud that is late for
    // it starts a group of its own, as it does upstream (a Finished collector that matches is not joined).
    collector.reset();
}

// publish_clouds of the node: the warnings of the result, the decision to send the cloud (a cloud older than the last one is
// dropped, unless the bag looped), the cloud, its info and the status.
void ConcatenateAndTimeSyncNode::publishClouds(ConcatenatedCloudResult<PointCloud2>&& result,
                                               const std::shared_ptr<CollectorInfoBase>& collector_info, double now_sec)
{
    // should never come to this state.
    if (result.concatenate_cloud_ptr == nullptr) {
        HYPHA_LOG_ERROR("Concatenated cloud is a nullptr.");
        return;
    }

    if (result.motion_compensation_status == MotionCompensationStatus::kNoTwistAvailable) {
        HYPHA_LOG_WARN_THROTTLE(10.0, "No twist is available. Please confirm twist topic and timestamp. Leaving point cloud untransformed.");
    }
    if (result.motion_compensation_status == MotionCompensationStatus::kTwistTimeGapTooLarge) {
        HYPHA_LOG_WARN_THROTTLE(10.0, "Time difference is too large. Cloud not interpolate. Please confirm twist topic and timestamp");
    }

    if (!result.dropped_sources_missing_transform.empty()) {
        std::string dropped_frames;
        for (const DroppedSource& source : result.dropped_sources_missing_transform) {
            if (!dropped_frames.empty()) {
                dropped_frames += ", ";
            }
            dropped_frames += source.frame_id;
        }
        HYPHA_LOG_ERROR_THROTTLE(10.0,
                                 "No transform to output frame '{}' was available for frame(s) [{}]; their point clouds were dropped "
                                 "from the concatenation. Please confirm the TF tree and sensor extrinsics.",
                                 output_frame_, dropped_frames);
    }

    const bool is_concatenated_cloud_empty = result.concatenate_cloud_ptr->width * result.concatenate_cloud_ptr->height == 0;
    if (is_concatenated_cloud_empty) {
        HYPHA_LOG_ERROR("Concatenated cloud is an empty pointcloud.");
    }

    const double current_concatenate_cloud_timestamp = toSeconds(result.concatenate_cloud_ptr->header.stamp);
    bool publish_pointcloud = false;
    bool drop_previous_but_late_pointcloud = false;
    if (current_concatenate_cloud_timestamp < latest_concatenate_cloud_timestamp_ && !publish_previous_but_late_pointcloud_) {
        // Publish the cloud if the rosbag replays in loop
        if (latest_concatenate_cloud_timestamp_ - current_concatenate_cloud_timestamp > rosbag_length_) {
            publish_pointcloud = true;  // Force publishing in this case
        } else {
            drop_previous_but_late_pointcloud = true;  // Otherwise, drop the late pointcloud
        }
    } else {
        publish_pointcloud = true;
    }

    if (publish_pointcloud) {
        latest_concatenate_cloud_timestamp_ = current_concatenate_cloud_timestamp;
        output.send(std::move(*result.concatenate_cloud_ptr));
        // the transformed raw pointclouds
        if (publish_synchronized_pointcloud_ && result.topic_to_transformed_cloud_map) {
            for (CloudInput& input : inputs_) {
                const auto found = result.topic_to_transformed_cloud_map->find(input.name);
                if (found == result.topic_to_transformed_cloud_map->end()) {
                    HYPHA_LOG_WARN("transformed_raw_points[{}] is nullptr, skipping pointcloud publish.", input.name);
                    continue;
                }
                input.synchronized->send(std::move(*found->second));
            }
        }
    }
    output_info.send(std::move(*result.concatenation_info_ptr));

    // check_concat_status
    diagnostic_msgs::DiagnosticStatus status;
    if (!publish_pointcloud && !drop_previous_but_late_pointcloud) {
        status.level = diagnostic_msgs::DiagnosticStatus::OK;
        status.message = "Concatenate node launched successfully, but waiting for input pointcloud";
    } else {
        ConcatenationDiagnosticsSummary summary;
        summary.concatenated_cloud_timestamp_sec = current_concatenate_cloud_timestamp;
        summary.is_concatenated_cloud_empty = is_concatenated_cloud_empty;
        if (const auto naive = std::dynamic_pointer_cast<NaiveCollectorInfo>(collector_info)) {
            summary.first_arrival_time = naive->timestamp;
        } else if (const auto advanced = std::dynamic_pointer_cast<AdvancedCollectorInfo>(collector_info)) {
            summary.reference_window = ReferenceWindow{advanced->timestamp, advanced->noise_window};
        }
        summary.topic_to_original_stamp = result.topic_to_original_stamp_map;
        for (const DroppedSource& source : result.dropped_sources_missing_transform) {
            summary.topics_missing_transform.push_back(source.topic);
            summary.frames_missing_transform.push_back(source.frame_id);
        }

        ConcatenationDiagnosticsOptions options;
        options.processing_time_ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - step_started_).count();
        options.now_sec = now_sec;
        options.drop_previous_but_late = drop_previous_but_late_pointcloud;
        status = build_diagnostic_status(summary, input_names_, options);
    }
    status.name = diagnostic_name_;
    diagnostic_msgs::DiagnosticArray array;
    array.header.stamp = hypha::toRosTime(hypha::Time::fromNanos(static_cast<int64_t>(now_sec * 1e9)));
    array.status.push_back(std::move(status));
    diagnostics.send(std::move(array));
}

}  // namespace autoware_concatenate_and_time_sync
