#pragma once

/// @file
/// The euclidean clustering of Autoware (autoware_euclidean_cluster) as triggered cycles: `EuclideanClusterNode` (the
/// euclidean_cluster of upstream: PCL's clustering of the points, in 2D unless `use_height`) and
/// `VoxelGridBasedEuclideanClusterNode` (the voxel_grid_based_euclidean_cluster: the points are voxelised, the voxels are
/// clustered, and a cluster that is too large is split). The two read the same cloud and send the same objects, so they are
/// one template over the clustering.
/// - input: Arrivals, a trigger. A queue of max_queue_size clouds, each read in place, where it arrived (a view).
/// - output: the clusters as DetectedObjectsWithFeature, with the header of the cloud: one object for each cluster, its
///   points as the cluster of its feature, its position the centroid, its classification UNKNOWN with probability 1. An
///   empty cloud is sent as an empty list of objects.
/// - debug_clusters: the clusters in one cloud, coloured by cluster; sent only when somebody reads it (upstream: when it had
///   a subscriber).
/// - debug_cyclic_time_ms, debug_processing_time_ms, debug_pipeline_latency_ms: upstream's debug publisher.
/// - diagnostics: the status of the node, 1 time a second.

#include <hypha/diagnostic_updater.h>
#include <hypha/hypha.h>

#include <autoware_internal_debug_msgs/Float64Stamped.h>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <sensor_msgs/PointCloud2.h>
#include <tier4_perception_msgs/DetectedObjectsWithFeature.h>

#include "autoware/euclidean_cluster/euclidean_cluster.hpp"
#include "autoware/euclidean_cluster/utils.hpp"
#include "autoware/euclidean_cluster/voxel_grid_based_euclidean_cluster.hpp"
#include "autoware_euclidean_cluster/qos.h"

#include <autoware_utils_system/stop_watch.hpp>

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

namespace autoware_euclidean_cluster {

/// What the two nodes differ in: how the clusters of a cloud are made.
struct EuclideanClustering
{
    static constexpr const char* name = "euclidean_cluster";
    /// Upstream's constructor of EuclideanClusterNode: the parameters by their names.
    static std::shared_ptr<autoware::euclidean_cluster::EuclideanCluster> make();
    static void cluster(autoware::euclidean_cluster::EuclideanCluster& clustering,
                        const autoware::euclidean_cluster::PointCloud2ConstPtr& input,
                        tier4_perception_msgs::DetectedObjectsWithFeature& output);
};

struct VoxelGridBasedClustering
{
    static constexpr const char* name = "voxel_grid_based_euclidean_cluster";
    static std::shared_ptr<autoware::euclidean_cluster::VoxelGridBasedEuclideanCluster> make();
    static void cluster(autoware::euclidean_cluster::VoxelGridBasedEuclideanCluster& clustering,
                        const autoware::euclidean_cluster::PointCloud2ConstPtr& input,
                        tier4_perception_msgs::DetectedObjectsWithFeature& output);
};

template <typename Clustering>
class ClusterNode final : public hypha::CycleNode
{
  public:
    using PointCloud2 = sensor_msgs::PointCloud2;
    using Objects = tier4_perception_msgs::DetectedObjectsWithFeature;
    using Float64Stamped = autoware_internal_debug_msgs::Float64Stamped;

    Arrivals<hypha::View<PointCloud2>> input{
        *this, "input", hypha::cloudQos,
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3)))};
    // one output for each cloud of a step: the bound of the queue
    Output<Objects> output{
        *this, "output",
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3))),
        maxPayloadDynamic(hypha::config().required<uint64_t>(
            "output_max_bytes", hypha::constraints::range(1, 1 << 30)))};
    Output<PointCloud2> debug_clusters{
        *this, "debug_clusters", optionalTopic, hypha::cloudQos,
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3))),
        maxPayloadDynamic(hypha::config().required<uint64_t>(
            "output_max_bytes", hypha::constraints::range(1, 1 << 30)))};
    Output<Float64Stamped>                   debug_cyclic_time_ms{*this, "debug_cyclic_time_ms", optionalTopic, perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3)))};
    Output<Float64Stamped>                   debug_processing_time_ms{*this, "debug_processing_time_ms", optionalTopic, perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3)))};
    Output<Float64Stamped>                   debug_pipeline_latency_ms{*this, "debug_pipeline_latency_ms", optionalTopic, perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3)))};
    Output<diagnostic_msgs::DiagnosticArray> diagnostics{*this, "diagnostics"};

    /// Reads the parameters. @throws hypha::ConfigError for a value that is out of range or missing.
    ClusterNode();

    void setup(hypha::Node&) override;
    void step(const hypha::CycleTime& time) override;

    uint64_t cloudsProcessed() const { return clouds_; }
    uint64_t emptyClouds() const { return empty_clouds_; }
    size_t   lastClusterCount() const { return last_clusters_; }

  private:
    void onPointCloud(const autoware::euclidean_cluster::PointCloud2ConstPtr& input, const hypha::CycleTime& time);
    void statusDiagnostics(hypha::DiagnosticStatusWrapper& status);

    decltype(Clustering::make())                                cluster_;
    hypha::DiagnosticUpdater                                    diagnostic_updater_;
    autoware_utils_system::StopWatch<std::chrono::milliseconds> stop_watch_;
    uint64_t                                                    clouds_{0};
    uint64_t                                                    empty_clouds_{0};
    size_t                                                      last_clusters_{0};
};

using EuclideanClusterNode = ClusterNode<EuclideanClustering>;
using VoxelGridBasedEuclideanClusterNode = ClusterNode<VoxelGridBasedClustering>;

}  // namespace autoware_euclidean_cluster
