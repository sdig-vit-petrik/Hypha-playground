#include <hypha/hypha.h>
#include <hypha/companions/node_state.h>

HYPHA_LOG_MODULE_INIT("roi_cluster_fusion")

#include "autoware_image_projection_based_fusion/roi_cluster_fusion_node.h"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <list>
#include <utility>

namespace autoware_image_projection_based_fusion {

namespace fusion = autoware::image_projection_based_fusion;
namespace constraints = hypha::constraints;

namespace {

double toSeconds(const std_msgs::Header& header)
{
    return static_cast<double>(header.stamp.secs) + static_cast<double>(header.stamp.nsecs) * 1e-9;
}

/// upstream's transformToEigen (utils.cpp), of the SDK's transform
Eigen::Affine3d transformToEigen(const geometry_msgs::Transform& t)
{
    Eigen::Affine3d a;
    a = Eigen::Translation3d(t.translation.x, t.translation.y, t.translation.z)
        * Eigen::Quaterniond(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z);
    return a;
}

/// Whether two calibrations are the same camera's (the header changes with every message).
bool sameCalibration(const sensor_msgs::CameraInfo& a, const sensor_msgs::CameraInfo& b)
{
    return a.width == b.width && a.height == b.height && a.distortion_model == b.distortion_model && a.D == b.D && a.K == b.K
           && a.R == b.R && a.P == b.P;
}

fusion::RoiClusterFusionParameters readParameters()
{
    const hypha::ConfigView config = hypha::config();
    fusion::RoiClusterFusionParameters p;
    p.strict_iou_match_mode = config.required<std::string>("strict_iou_match_mode");
    p.rough_iou_match_mode = config.required<std::string>("rough_iou_match_mode");
    for (const std::string& mode : {p.strict_iou_match_mode, p.rough_iou_match_mode}) {
        if (!fusion::IOU_MODE_MAP.contains(mode)) {
            throw hypha::ConfigError("hypha: iou match mode '" + mode + "' is none of iou, iou_x, iou_y");
        }
    }
    p.use_cluster_semantic_type = config.required<bool>("use_cluster_semantic_type");
    p.only_allow_inside_cluster = config.required<bool>("only_allow_inside_cluster");
    p.roi_scale_factor = config.required<double>("roi_scale_factor", constraints::positive());
    const hypha::ConfigView iou = hypha::config("iou_threshold");
    p.iou_threshold.BICYCLE = static_cast<float>(iou.required<double>("BICYCLE", constraints::range(0.0, 1.0)));
    p.iou_threshold.BUS = static_cast<float>(iou.required<double>("BUS", constraints::range(0.0, 1.0)));
    p.iou_threshold.CAR = static_cast<float>(iou.required<double>("CAR", constraints::range(0.0, 1.0)));
    p.iou_threshold.TRAILER = static_cast<float>(iou.required<double>("TRAILER", constraints::range(0.0, 1.0)));
    p.iou_threshold.MOTORCYCLE = static_cast<float>(iou.required<double>("MOTORCYCLE", constraints::range(0.0, 1.0)));
    p.iou_threshold.PEDESTRIAN = static_cast<float>(iou.required<double>("PEDESTRIAN", constraints::range(0.0, 1.0)));
    p.iou_threshold.TRUCK = static_cast<float>(iou.required<double>("TRUCK", constraints::range(0.0, 1.0)));
    p.iou_threshold.UNKNOWN = static_cast<float>(iou.required<double>("UNKNOWN", constraints::range(0.0, 1.0)));
    p.iou_threshold.ANIMAL = static_cast<float>(iou.required<double>("ANIMAL", constraints::range(0.0, 1.0)));
    p.iou_threshold.HAZARD = static_cast<float>(iou.required<double>("HAZARD", constraints::range(0.0, 1.0)));
    p.remove_unknown = config.required<bool>("remove_unknown");
    p.fusion_distance = config.required<double>("fusion_distance", constraints::positive());
    p.strict_iou_fusion_distance = config.required<double>("strict_iou_fusion_distance", constraints::positive());
    const hypha::ConfigView pedestrian = hypha::config("pedestrian_size_validation");
    p.pedestrian_size_params.enable_size_validation = pedestrian.required<bool>("enable");
    p.pedestrian_size_params.min_width = pedestrian.required<double>("min_width", constraints::positive());
    p.pedestrian_size_params.max_width = pedestrian.required<double>("max_width", constraints::positive());
    return p;
}

}  // namespace

RoiClusterFusionNode::Camera::Camera(
    hypha::Cycle& cycle, std::string camera_name, uint32_t queue_size, double offset, double window, bool unrectify,
    bool approximate)
: name(std::move(camera_name)),
  offset(offset),
  window(window),
  unrectify(unrectify),
  approximate(approximate),
  rois(cycle, "rois_" + name, hypha::perStep(queue_size)),
  camera_info(cycle, "camera_info_" + name)
{
}

RoiClusterFusionNode::RoiClusterFusionNode()
: fusion_(readParameters()),
  timeout_sec_(hypha::config().required<double>("msg3d_timeout_sec", constraints::positive())),
  max_groups_(hypha::config().required<uint32_t>("max_queue_size", constraints::range(1, 3))),
  cell_width_(static_cast<float>(hypha::config().required<double>("approximation_grid_cell_width", constraints::positive()))),
  cell_height_(static_cast<float>(hypha::config().required<double>("approximation_grid_cell_height", constraints::positive())))
{
    const hypha::ConfigView config = hypha::config();
    const std::vector<std::string> names = config.required<std::vector<std::string>>("camera_names");
    const std::vector<double> offsets = config.required<std::vector<double>>("rois_timestamp_offsets");
    const std::vector<double> windows = hypha::config("matching_strategy").required<std::vector<double>>("rois_timestamp_noise_window");
    const std::vector<bool> unrectified = config.required<std::vector<bool>>("point_project_to_unrectified_image");
    const std::vector<bool> approximate = config.required<std::vector<bool>>("approximate_camera_projection");
    if (names.empty()) {
        throw hypha::ConfigError("hypha: camera_names is empty: the fusion needs a camera");
    }
    for (const size_t count : {offsets.size(), windows.size(), unrectified.size(), approximate.size()}) {
        if (count != names.size()) {
            throw hypha::ConfigError(
                "hypha: rois_timestamp_offsets, rois_timestamp_noise_window, point_project_to_unrectified_image and "
                "approximate_camera_projection need one value for each of the " + std::to_string(names.size()) + " camera_names");
        }
    }
    const uint32_t queue_size = config.required<uint32_t>("max_queue_size", constraints::range(1, 3));
    for (size_t i = 0; i < names.size(); ++i) {
        this->cameras_.emplace_back(*this, names[i], queue_size, offsets[i], windows[i], unrectified[i], approximate[i]);
    }
}

void RoiClusterFusionNode::setup(hypha::Node&)
{
    this->setTrigger(this->clusters);
    for (Camera& camera : this->cameras_) {
        this->setTrigger(camera.rois);
    }
}

hypha::State RoiClusterFusionNode::step(const hypha::CycleTime& time)
{
    const double now = static_cast<double>(time.now.nanos()) * 1e-9;

    for (Camera& camera : this->cameras_) {
        for (const Objects& rois : camera.rois.samples()) {
            camera.buffer.push_back(rois);
        }
    }
    for (const Objects& clusters_msg : this->clusters.samples()) {
        Group group;
        group.clusters = clusters_msg;
        group.stamp = toSeconds(clusters_msg.header);
        group.arrival = now;
        group.matched.assign(this->cameras_.size(), nullptr);
        this->groups_.push_back(std::move(group));
    }

    // a group that finds the queue full is fused with what has come: the ROIs of its cameras are late, and the clusters must go on
    size_t budget = this->max_groups_;   // the outputs of a step
    while (this->groups_.size() > this->max_groups_) {
        HYPHA_LOG_WARN_THROTTLE(5.0, "{} groups of clusters wait for ROIs: the oldest is fused without the ROIs that are missing", this->groups_.size());
        this->ready(this->groups_.front(), now);   // the cameras that have joined it
        this->fuse(this->groups_.front());
        this->groups_.pop_front();
        --budget;
    }

    // the oldest group first: a group is fused, in the order its clusters arrived, when it is ready
    while (budget > 0 && !this->groups_.empty() && this->ready(this->groups_.front(), now)) {
        this->fuse(this->groups_.front());
        this->groups_.pop_front();
        --budget;
    }

    // a ROI message that no group waiting can still match is forgotten: older than the oldest group's window
    const double oldest = this->groups_.empty() ? now : this->groups_.front().stamp;
    for (Camera& camera : this->cameras_) {
        while (!camera.buffer.empty() && toSeconds(camera.buffer.front().header) < oldest + camera.offset - camera.window
               && (camera.buffer.size() > 1 || this->groups_.empty())) {
            camera.buffer.pop_front();
        }
    }
    return hypha::companions::stateOf(this->clusters, "set of clusters");
}

bool RoiClusterFusionNode::ready(Group& group, double now)
{
    bool complete = true;
    size_t index = 0;
    for (Camera& camera : this->cameras_) {
        const double wanted = group.stamp + camera.offset;
        const Objects* best = nullptr;
        double best_distance = camera.window;
        for (const Objects& rois : camera.buffer) {
            const double distance = std::abs(toSeconds(rois.header) - wanted);
            if (distance <= best_distance) {
                best = &rois;
                best_distance = distance;
            }
        }
        group.matched[index] = best;
        // none can match any more: the newest ROI of the camera is past the window
        const bool passed = !camera.buffer.empty() && toSeconds(camera.buffer.back().header) > wanted + camera.window;
        complete = complete && (best != nullptr || passed);
        ++index;
    }
    return complete || now - group.arrival >= this->timeout_sec_;
}

void RoiClusterFusionNode::fuse(Group& group)
{
    // upstream's FusionNode::fusion_callback: preprocess, the fusion on the image of each camera, postprocess
    Objects processing = group.clusters;
    this->fusion_.preprocess(processing);

    size_t index = 0;
    for (Camera& camera : this->cameras_) {
        const Objects* rois = group.matched[index++];
        if (rois == nullptr) {
            continue;
        }
        if (!camera.camera_info.has()) {
            HYPHA_LOG_WARN_THROTTLE(5.0, "no camera info of '{}' yet: its ROIs are not used", camera.name);
            continue;
        }
        const CameraInfo& info = camera.camera_info.lastKnown();
        if (!camera.projected_info || !sameCalibration(*camera.projected_info, info)) {
            if (!fusion::check_camera_info(info)) {
                HYPHA_LOG_ERROR_THROTTLE(5.0, "the camera info of '{}' is not supported: its ROIs are not used", camera.name);
                continue;
            }
            camera.projection = std::make_unique<fusion::CameraProjection>(
                info, this->cell_width_, this->cell_height_, camera.unrectify, camera.approximate);
            camera.projection->initialize();
            camera.projected_info = info;
        }
        // from the frame of the clusters to the camera's (the frame of its ROIs), at their stamp
        const auto found = this->transforms.lookup(
            rois->header.frame_id, group.clusters.header.frame_id,
            hypha::Time::fromNanos(static_cast<int64_t>(rois->header.stamp.secs) * 1'000'000'000LL + rois->header.stamp.nsecs));
        if (!found) {
            HYPHA_LOG_WARN_THROTTLE(5.0, "Failed to get transform from {} to {} ({})", group.clusters.header.frame_id,
                                    rois->header.frame_id, hypha::name(found.error()));
            continue;
        }
        this->fusion_.fuse_on_single_image(
            group.clusters, *camera.projection, transformToEigen(found->transform), *rois, processing);
    }

    Objects result;
    this->fusion_.postprocess(processing, result);
    this->output.send(result);
}

}  // namespace autoware_image_projection_based_fusion
