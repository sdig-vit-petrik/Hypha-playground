#pragma once

/// @file
/// ConcatenateAndTimeSyncNode: the concatenate and time sync of Autoware (concatenate_and_time_sync_node of
/// autoware_pointcloud_preprocessor) as a triggered cycle. The clouds of several lidars are grouped by their stamps (the naive
/// or the advanced matching strategy of upstream), a group that has a cloud of every input, or that waited `timeout_sec`, is
/// brought into `output_frame`, compensated for the motion of the vehicle between the stamps, and sent as one cloud with the
/// info of the concatenation; with `publish_synchronized_pointcloud` each compensated cloud is sent too.
/// - the clouds: one Arrivals port of a view for each name of `input_names`, all triggers (a cloud is read where it arrived). A
///   cloud that has to wait for the others of its group is copied (hypha::toMessage) when the collector keeps it.
/// - twist or odom (`input_twist_topic_type`; only with `is_motion_compensated`): Arrivals, read in each step before the cloud.
/// - transforms: the transform of the frame of a cloud into `output_frame`, looked up when the cloud arrives.
/// - output, output_info: the concatenated cloud and its info. `<name>_synchronized`: the cloud of each input.
/// - diagnostics: the status of each concatenation.
/// The timeout is checked in each step: the first step at or after its instant sends the group, and with no cloud the fallback step
/// of the triggers does (the shortest `silence_ms` of the inputs after the last step).

#include <hypha/hypha.h>
#include <hypha/tf/transforms.h>

#include <diagnostic_msgs/DiagnosticArray.h>
#include <geometry_msgs/TwistWithCovarianceStamped.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/PointCloud2.h>

#include <autoware_sensing_msgs/ConcatenatedPointCloudInfo.h>

#include "autoware/pointcloud_preprocessor/concatenate_data/cloud_collector_core.hpp"
#include "autoware/pointcloud_preprocessor/concatenate_data/combine_cloud_handler.hpp"
#include "autoware/pointcloud_preprocessor/concatenate_data/matching_policy.hpp"

#include <chrono>
#include <list>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace autoware_concatenate_and_time_sync {

class ConcatenateAndTimeSyncNode final : public hypha::CycleNode
{
  public:
    using PointCloud2 = sensor_msgs::PointCloud2;
    using PointCloud2ConstPtr = hypha::ViewPtr<PointCloud2>;

    /// The type that the collector core keeps its clouds as: a view (the core reads `PointCloudMsgT::ConstSharedPtr`).
    struct ViewCloud
    {
        using ConstSharedPtr = PointCloud2ConstPtr;
    };
    using Collector = autoware::pointcloud_preprocessor::CloudCollectorCore<ViewCloud>;

    /// One cloud input of `input_names`: its table [ports.inputs.<name>] holds the topic and the silence_ms, and with
    /// `publish_synchronized_pointcloud` [ports.outputs.<name>_synchronized] the topic of its synchronized cloud.
    struct CloudInput
    {
        CloudInput(hypha::Cycle& cycle, const std::string& name, uint32_t queue_size, std::optional<uint64_t> cloud_max_bytes);

        std::string                                  name;
        hypha::Arrivals<hypha::View<PointCloud2>>    port;
        std::optional<hypha::Output<PointCloud2>>    synchronized;
    };

    /// Reads the parameters. @throws hypha::ConfigError for a value that is out of range or missing.
    ConcatenateAndTimeSyncNode();

    void setup(hypha::Node&) override;
    hypha::State step(const hypha::CycleTime& time) override;

    hypha::Output<PointCloud2> output;
    hypha::Output<autoware_sensing_msgs::ConcatenatedPointCloudInfo> output_info{*this, "output_info"};
    hypha::Output<diagnostic_msgs::DiagnosticArray> diagnostics{*this, "diagnostics"};
    hypha::Transforms transforms{
        *this, hypha::tf::DEFAULT_CACHE,
        hypha::TransformTopics{.tf = hypha::config().optional<std::string>("tf_topic", std::string("/tf"))}};

    /// The cloud inputs, in the order of `input_names`, and the input of the motion (the one that `input_twist_topic_type` names).
    std::list<CloudInput>& inputs()
    {
        return inputs_;
    }
    std::optional<hypha::Arrivals<geometry_msgs::TwistWithCovarianceStamped>>& twist()
    {
        return twist_;
    }
    std::optional<hypha::Arrivals<nav_msgs::Odometry>>& odom()
    {
        return odom_;
    }

  private:
    void cloudCallback(const std::string& topic, const PointCloud2ConstPtr& cloud, double arrival_time);
    Collector& selectCollector(const std::string& topic, const PointCloud2ConstPtr& cloud, double arrival_time);
    void concatenate(Collector& collector, double now_sec);
    void publishClouds(autoware::pointcloud_preprocessor::ConcatenatedCloudResult<PointCloud2>&& result,
                       const std::shared_ptr<autoware::pointcloud_preprocessor::CollectorInfoBase>& collector_info,
                       double now_sec);

    std::vector<std::string>                                          input_names_;
    std::string                                                       output_frame_;
    std::string                                                       diagnostic_name_;
    std::chrono::steady_clock::time_point                             step_started_;
    double                                                            timeout_sec_;
    double                                                            rosbag_length_;
    bool                                                              is_motion_compensated_;
    bool                                                              publish_synchronized_pointcloud_;
    bool                                                              publish_previous_but_late_pointcloud_;
    autoware::pointcloud_preprocessor::MatchingStrategyType           matching_strategy_;
    std::unique_ptr<autoware::pointcloud_preprocessor::MatchingPolicy> policy_;
    std::unique_ptr<autoware::pointcloud_preprocessor::CombineCloudHandler<PointCloud2>> handler_;

    std::list<CloudInput>                                             inputs_;
    std::optional<hypha::Arrivals<geometry_msgs::TwistWithCovarianceStamped>> twist_;
    std::optional<hypha::Arrivals<nav_msgs::Odometry>>                odom_;

    // upstream: num_of_collectors, the groups that wait for their clouds at one time
    static constexpr size_t     kCollectors = 3;
    std::vector<Collector>      collectors_;
    /// The arrival time of the first cloud of each collector's group: its timeout runs from it.
    std::vector<double>         group_started_;
    double                      latest_concatenate_cloud_timestamp_{0.0};
};

}  // namespace autoware_concatenate_and_time_sync
