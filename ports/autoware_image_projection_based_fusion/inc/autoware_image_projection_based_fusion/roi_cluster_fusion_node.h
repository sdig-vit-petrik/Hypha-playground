#pragma once

/// @file
/// RoiClusterFusionNode: roi_cluster_fusion of Autoware (autoware_image_projection_based_fusion) as a cycle. The clusters of `clusters`
/// are projected into the images of the cameras, matched with the ROIs that a 2D detector found in them, and the label of a matched
/// ROI goes to the cluster; the clusters no ROI labelled are dropped (`remove_unknown`).
/// - clusters: Arrivals, a trigger: the clusters (DetectedObjectsWithFeature, a cloud for each object).
/// - rois_<camera>, camera_info_<camera>: for each camera of `camera_names`: Arrivals of its ROIs (a trigger, too: a ROI that arrives
///   after its clusters completes the group), and Latest of its camera info. The calibration of a camera does not change from
///   frame to frame: the newest is used (the projection is rebuilt when it changes).
/// - transforms: the frame of the clusters to the frame of a camera's ROIs (its optical frame), at the stamp of the ROIs.
/// - output: the fused clusters, with the header of the input.
/// The synchronisation is upstream's "advanced" strategy of its collectors, reduced to what a cycle needs: a group is the clusters
/// of one message (at most `max_queue_size` wait: when a cluster message finds that many waiting, the oldest group is fused with the
/// cameras that have joined it); a camera's ROI message joins it when its stamp is within `rois_timestamp_noise_window` of the clusters' stamp plus the
/// camera's `rois_timestamp_offsets`; the group is fused when every camera has joined or none can (the newest ROI of the camera is
/// past the window), or when it has waited `msg3d_timeout_sec` from its arrival (UPSTREAM.md, edit 2).

#include <hypha/hypha.h>
#include <hypha/qos.h>
#include <hypha/tf/transforms.h>

#include "autoware/image_projection_based_fusion/camera_projection.hpp"
#include "autoware/image_projection_based_fusion/roi_cluster_fusion.hpp"

#include <sensor_msgs/CameraInfo.h>
#include <tier4_perception_msgs/DetectedObjectsWithFeature.h>

#include <deque>
#include <list>
#include <memory>
#include <optional>
#include <string>
#include <vector>

// The service policy of the objects with a feature of the stack: the clusters, the ROIs and the fused clusters are this one type, and a topic
// refuses a port that names another policy than the node that made it (the name and the limits are those of the cluster node's own: its
// qos.h, the shape estimation's and the feature remover's).
template <>
struct hypha::QosOf<tier4_perception_msgs::DetectedObjectsWithFeature>
{
    static constexpr hypha::Qos value{.name = "cluster_objects", .publishers = 1, .subscribers = 2, .maxDepth = 3};
};

namespace autoware_image_projection_based_fusion {

class RoiClusterFusionNode final : public hypha::CycleNode
{
  public:
    using Objects = tier4_perception_msgs::DetectedObjectsWithFeature;
    using CameraInfo = sensor_msgs::CameraInfo;

    /// What a camera of the fusion has: its ports, and the ROIs and the projection it holds. Its name is the suffix of its ports,
    /// `rois_<name>` and `camera_info_<name>` ([ports.inputs.*]).
    struct Camera
    {
        Camera(hypha::Cycle& cycle, std::string name, uint32_t queue_size, double offset, double window, bool unrectify,
               bool approximate);

        std::string                       name;
        double                            offset;   // upstream: rois_timestamp_offsets
        double                            window;   // upstream: matching_strategy.rois_timestamp_noise_window
        bool                              unrectify;     // upstream: point_project_to_unrectified_image
        bool                              approximate;   // upstream: approximate_camera_projection
        hypha::Arrivals<Objects>          rois;
        hypha::Latest<CameraInfo>         camera_info;
        std::deque<Objects>               buffer;   // the ROI messages that may still match a group, oldest first
        std::unique_ptr<autoware::image_projection_based_fusion::CameraProjection> projection;
        std::optional<CameraInfo>         projected_info;   // the camera info that `projection` was made from
    };

    /// A group that waits for its ROIs: the clusters of one message, and the ROI message of each camera that has joined it.
    struct Group
    {
        Objects                           clusters;
        double                            stamp;     // of the clusters, in seconds
        double                            arrival;   // on the clock of the cycle
        std::vector<const Objects*>       matched;   // for each camera, the ROIs that joined (they stay in the buffer), or null
    };

    Arrivals<Objects> clusters{
        *this, "clusters",
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3)))};
    // a step fuses at most max_queue_size groups (the depth of the policy): one that is ready and over the bound waits for the next step
    Output<Objects> output{
        *this, "output",
        perStep(hypha::config().required<uint32_t>("max_queue_size", hypha::constraints::range(1, 3))),
        maxPayloadDynamic(hypha::config().required<uint64_t>("output_max_bytes", hypha::constraints::range(1, 1 << 30)))};
    hypha::Transforms transforms{
        *this, hypha::tf::DEFAULT_CACHE,
        hypha::TransformTopics{.tf = hypha::config().optional<std::string>("tf_topic", std::string("/tf"))}};

    /// Reads the parameters of upstream's node and of its fusion node. @throws hypha::ConfigError for a refused value.
    RoiClusterFusionNode();

    void setup(hypha::Node&) override;
    void step(const hypha::CycleTime& time) override;

    std::list<Camera>& cameras() { return cameras_; }

  private:
    /// The group is fused when every camera has joined it or can not, or when it has waited too long.
    bool ready(Group& group, double now);
    void fuse(Group& group);

    autoware::image_projection_based_fusion::RoiClusterFusion fusion_;
    std::list<Camera>                                          cameras_;
    std::deque<Group>                                          groups_;
    double                                                     timeout_sec_;
    size_t                                                     max_groups_;
    float                                                      cell_width_;
    float                                                      cell_height_;
};

}  // namespace autoware_image_projection_based_fusion
