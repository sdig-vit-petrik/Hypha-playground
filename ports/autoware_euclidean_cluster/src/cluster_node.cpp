#include <hypha/hypha.h>
#include <hypha/companions/node_state.h>

HYPHA_LOG_MODULE_INIT("euclidean_cluster")

#include "autoware_euclidean_cluster/cluster_node.h"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <vector>

namespace autoware_euclidean_cluster {

namespace {

namespace constraints = hypha::constraints;

int64_t stampNanos(const hypha_msgs::RosTime& stamp)
{
    return static_cast<int64_t>(stamp.secs) * 1'000'000'000LL + static_cast<int64_t>(stamp.nsecs);
}

}  // namespace

// The constructor of EuclideanClusterNode (euclidean_cluster_node.cpp): the parameters by their names.
std::shared_ptr<autoware::euclidean_cluster::EuclideanCluster> EuclideanClustering::make()
{
    const constraints::IntegerRange count = constraints::range(1, 100'000'000);  // a number of points or voxels
    const bool use_height = hypha::config().required<bool>("use_height");
    const int  min_points_per_cluster = static_cast<int>(hypha::config().required<int64_t>("min_points_per_cluster", count));
    const int  max_cluster_size = static_cast<int>(hypha::config().required<int64_t>("max_cluster_size", count));
    const float tolerance = static_cast<float>(hypha::config().required<double>("tolerance_m", constraints::positive()));
    return std::make_shared<autoware::euclidean_cluster::EuclideanCluster>(use_height, min_points_per_cluster, max_cluster_size, tolerance);
}

// onPointCloud of EuclideanClusterNode: convert to PCL, cluster, build the message
void EuclideanClustering::cluster(autoware::euclidean_cluster::EuclideanCluster& clustering,
                                  const autoware::euclidean_cluster::PointCloud2ConstPtr& input,
                                  tier4_perception_msgs::DetectedObjectsWithFeature& output)
{
    // convert ros to pcl
    pcl::PointCloud<pcl::PointXYZ>::Ptr raw_pointcloud_ptr(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*input, *raw_pointcloud_ptr);

    // clustering
    std::vector<pcl::PointCloud<pcl::PointXYZ>> clusters;
    clustering.cluster(raw_pointcloud_ptr, clusters);

    // build output msg
    autoware::euclidean_cluster::convertPointCloudClusters2Msg(input->header, clusters, output);
}

// The constructor of VoxelGridBasedEuclideanClusterNode: the parameters by their names.
std::shared_ptr<autoware::euclidean_cluster::VoxelGridBasedEuclideanCluster> VoxelGridBasedClustering::make()
{
    const constraints::IntegerRange count = constraints::range(1, 100'000'000);  // a number of points or voxels
    const bool  use_height = hypha::config().required<bool>("use_height");
    const int   min_points_per_cluster = static_cast<int>(hypha::config().required<int64_t>("min_points_per_cluster", count));
    const float tolerance = static_cast<float>(hypha::config().required<double>("tolerance_m", constraints::positive()));
    const float voxel_leaf_size = static_cast<float>(hypha::config().required<double>("voxel_leaf_size_m", constraints::positive()));
    const int   min_points_per_voxel = static_cast<int>(hypha::config().required<int64_t>("min_points_per_voxel", count));
    const int   large_cluster_voxel_count_threshold = static_cast<int>(hypha::config().required<int64_t>("large_cluster_voxel_count_threshold", count));
    const int   large_cluster_max_points_per_voxel = static_cast<int>(hypha::config().required<int64_t>("large_cluster_max_points_per_voxel", count));
    const int   max_voxels_per_cluster = static_cast<int>(hypha::config().required<int64_t>("max_voxels_per_cluster", count));
    return std::make_shared<autoware::euclidean_cluster::VoxelGridBasedEuclideanCluster>(
        use_height, min_points_per_cluster, tolerance, voxel_leaf_size, min_points_per_voxel,
        large_cluster_voxel_count_threshold, large_cluster_max_points_per_voxel, max_voxels_per_cluster);
}

void VoxelGridBasedClustering::cluster(autoware::euclidean_cluster::VoxelGridBasedEuclideanCluster& clustering,
                                       const autoware::euclidean_cluster::PointCloud2ConstPtr& input,
                                       tier4_perception_msgs::DetectedObjectsWithFeature& output)
{
    // cluster and build output msg
    clustering.cluster(input, output);
}

template <typename Clustering>
ClusterNode<Clustering>::ClusterNode()
: cluster_(Clustering::make()),
  diagnostic_updater_(diagnostics, hypha::config("node").template optional<std::string>("name", std::string(Clustering::name)))
{
    diagnostic_updater_.setHardwareID(Clustering::name);
    diagnostic_updater_.setPeriod(1.0);
    diagnostic_updater_.add("status", this, &ClusterNode::statusDiagnostics);
    stop_watch_.tic("cyclic_time");
    stop_watch_.tic("processing_time");
}

template <typename Clustering>
void ClusterNode<Clustering>::setup(hypha::Node&)
{
    this->setTrigger(this->input);
}

template <typename Clustering>
hypha::State ClusterNode<Clustering>::step(const hypha::CycleTime& time)
{
    for (const autoware::euclidean_cluster::PointCloud2ConstPtr& cloud : this->input.samples()) {
        this->onPointCloud(cloud, time);
    }
    diagnostic_updater_.update(time.now);
    return hypha::companions::stateOf(this->input, "cloud");
}

// onPointCloud
template <typename Clustering>
void ClusterNode<Clustering>::onPointCloud(const autoware::euclidean_cluster::PointCloud2ConstPtr& input_msg,
                                           const hypha::CycleTime& time)
{
    stop_watch_.toc("processing_time", true);
    ++clouds_;

    // check for empty point cloud
    if (input_msg->data.empty() || input_msg->width == 0 || input_msg->height == 0) {
        HYPHA_LOG_DEBUG("Empty point cloud received, skipping processing");
        ++empty_clouds_;
        last_clusters_ = 0;
        Objects empty;
        empty.header = input_msg->header;
        output.send(empty);
        return;
    }

    Objects objects;
    Clustering::cluster(*cluster_, input_msg, objects);
    last_clusters_ = objects.feature_objects.size();
    output.send(objects);

    // build debug msg
    if (debug_clusters.hasSubscribers()) {
        PointCloud2 debug;
        autoware::euclidean_cluster::convertObjectMsg2SensorMsg(objects, debug);
        debug_clusters.send(debug);
    }

    const double cyclic_time_ms = stop_watch_.toc("cyclic_time", true);
    const double processing_time_ms = stop_watch_.toc("processing_time", true);
    const double pipeline_latency_ms = static_cast<double>(stampNanos(time.stamp) - stampNanos(objects.header.stamp)) * 1e-6;
    Float64Stamped message;
    message.stamp = time.stamp;
    message.data = cyclic_time_ms;
    debug_cyclic_time_ms.send(message);
    message.data = processing_time_ms;
    debug_processing_time_ms.send(message);
    message.data = pipeline_latency_ms;
    debug_pipeline_latency_ms.send(message);
}

template <typename Clustering>
void ClusterNode<Clustering>::statusDiagnostics(hypha::DiagnosticStatusWrapper& status)
{
    status.add("clouds_processed", static_cast<int64_t>(clouds_));
    status.add("empty_clouds", static_cast<int64_t>(empty_clouds_));
    status.add("clusters_of_last_cloud", static_cast<int64_t>(last_clusters_));
    status.summary(diagnostic_msgs::DiagnosticStatus::OK, "OK");
}

template class ClusterNode<EuclideanClustering>;
template class ClusterNode<VoxelGridBasedClustering>;

}  // namespace autoware_euclidean_cluster
