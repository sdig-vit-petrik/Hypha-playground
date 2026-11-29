#pragma once

/// @file
/// The pointcloud based occupancy grid map of Autoware (autoware_probabilistic_occupancy_grid_map) as a triggered cycle.
/// A grid map is made of a raw cloud (what the sensor saw, the free space: every point is a ray that is traced) and an obstacle cloud
/// (what of it is an obstacle) of the same stamp: free space along the rays, an obstacle at their end, unknown behind the obstacles; the
/// grid of a frame is then merged into the grid of the node with a binary Bayes filter (unless `enable_single_frame_mode`).
/// - raw_pointcloud, obstacle_pointcloud: Arrivals, each a queue of max_queue_size clouds, read in place (views). The obstacle cloud
///   is the trigger: the obstacle segmentation (the ground filter) sends it after the raw cloud it was made of, and a pair is the
///   latest cloud of each with the same stamp, as upstream's two callbacks make it.
/// - occupancy_grid_map: the grid in `map_frame`, centred on the grid map origin frame, aligned to the cells of its resolution.
/// - transforms: map <- base_link, map <- scan origin and map <- grid map origin at the stamp of the raw cloud, and the clouds into
///   base_link when the height filter is on. A transform that is missing at the time of the cloud drops the pair, as upstream's
///   lookup that threw did (it waited 0.5 s for the transform; a cycle never waits).
/// - debug_cyclic_time_ms, debug_processing_time_ms, debug_pipeline_latency_ms: upstream's debug publisher.
/// - diagnostics: the status of the node, once a second (upstream: a diagnostic for each grid: the processing time against its
///   tolerance, as the same ERROR/WARN/OK levels).

#include <hypha/diagnostic_updater.h>
#include <hypha/hypha.h>
#include <hypha/tf/transforms.h>

#include <autoware_internal_debug_msgs/Float64Stamped.h>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <nav_msgs/OccupancyGrid.h>
#include <sensor_msgs/PointCloud2.h>

#include "autoware/probabilistic_occupancy_grid_map/costmap_2d/occupancy_grid_map_base.hpp"
#include "autoware/probabilistic_occupancy_grid_map/updater/ogm_updater_interface.hpp"
#include "autoware/probabilistic_occupancy_grid_map/utils/host_pointcloud.hpp"
#include "autoware_probabilistic_occupancy_grid_map/qos.h"

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

namespace autoware_probabilistic_occupancy_grid_map {

class PointcloudBasedOccupancyGridMapNode final : public hypha::CycleNode
{
  public:
    using PointCloud2 = sensor_msgs::PointCloud2;
    using PointCloud2ConstPtr = hypha::ViewPtr<PointCloud2>;
    using OccupancyGrid = nav_msgs::OccupancyGrid;
    using Float64Stamped = autoware_internal_debug_msgs::Float64Stamped;

    // keep_last(1) of upstream's SensorDataQoS: the latest cloud is the one that counts; a few are kept for a step that takes more
    Arrivals<hypha::View<PointCloud2>> raw_pointcloud{
        *this, "raw_pointcloud", hypha::cloudQos,
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3)))};
    Arrivals<hypha::View<PointCloud2>> obstacle_pointcloud{
        *this, "obstacle_pointcloud", hypha::cloudQos,
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3)))};
    // one grid for each pair of a step: the bound of the queue; the payload is the grid's cells and a header
    Output<OccupancyGrid> occupancy_grid_map{
        *this, "occupancy_grid_map",
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3))),
        maxPayloadDynamic(hypha::config().required<uint64_t>(
            "grid_max_bytes", hypha::constraints::range(1, 1 << 30)))};
    Output<Float64Stamped>                   debug_cyclic_time_ms{*this, "debug_cyclic_time_ms", optionalTopic, perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3)))};
    Output<Float64Stamped>                   debug_processing_time_ms{*this, "debug_processing_time_ms", optionalTopic, perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3)))};
    Output<Float64Stamped>                   debug_pipeline_latency_ms{*this, "debug_pipeline_latency_ms", optionalTopic, perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3)))};
    Output<diagnostic_msgs::DiagnosticArray> diagnostics{*this, "diagnostics"};
    // The dynamic transforms come from `tf_topic` (default /tf); "" reads /tf_static only (a system whose frames are static).
    hypha::Transforms                        transforms{
        *this, hypha::tf::DEFAULT_CACHE,
        hypha::TransformTopics{.tf = hypha::config().optional<std::string>("tf_topic", std::string("/tf"))}};

    /// Reads the parameters. @throws hypha::ConfigError for a value that is out of range, missing, or not supported.
    PointcloudBasedOccupancyGridMapNode();

    void setup(hypha::Node&) override;
    void step(const hypha::CycleTime& time) override;

    uint64_t gridsPublished() const { return grids_; }
    uint64_t pairsDropped() const { return dropped_; }

  private:
    /// onPointcloudWithObstacleAndRaw: one grid of a raw cloud and an obstacle cloud of the same stamp.
    void onPointcloudWithObstacleAndRaw(const hypha::CycleTime& time);
    /// The transform of a cloud into `target_frame` at its stamp (utils::transformPointcloudAsync).
    bool transformPointcloud(HostPointCloud2 & cloud, const std::string & target_frame);
    /// OccupancyGridMapToMsgPtr and the publish: the cells are written into a loan of the output.
    void sendOccupancyGrid(
        const std::string& frame_id, const hypha_msgs::RosTime& stamp, float robot_pose_z,
        const nav2_costmap_2d::Costmap2D& grid);
    void checkProcessingTime(double processing_time_ms, const hypha::CycleTime& time);
    void statusDiagnostics(hypha::DiagnosticStatusWrapper& status);

    std::unique_ptr<autoware::occupancy_grid_map::costmap_2d::OccupancyGridMapInterface>        occupancy_grid_map_ptr_;
    std::unique_ptr<autoware::occupancy_grid_map::costmap_2d::OccupancyGridMapUpdaterInterface> occupancy_grid_map_updater_ptr_;

    HostPointCloud2 raw_pointcloud_;
    HostPointCloud2 obstacle_pointcloud_;
    bool                                          has_raw_{false};
    bool                                          has_obstacle_{false};

    // parameters
    std::string map_frame_;
    std::string base_link_frame_;
    std::string gridmap_origin_frame_;
    std::string scan_origin_frame_;
    bool        use_height_filter_;
    double      min_height_;
    double      max_height_;
    bool        enable_single_frame_mode_;
    double      processing_time_tolerance_ms_;
    double      processing_time_consecutive_excess_tolerance_ms_;

    hypha::DiagnosticUpdater diagnostic_updater_;
    std::chrono::steady_clock::time_point last_cycle_{std::chrono::steady_clock::now()};
    std::optional<std::chrono::steady_clock::time_point> last_normal_time_;
    uint8_t                  diagnostic_level_{0};
    std::string              diagnostic_message_{"no grid yet"};
    double                   last_processing_time_ms_{0.0};
    double                   consecutive_excess_ms_{0.0};
    uint64_t                 grids_{0};
    uint64_t                 dropped_{0};
};

}  // namespace autoware_probabilistic_occupancy_grid_map
