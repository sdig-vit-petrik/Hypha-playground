#include <hypha/hypha.h>
#include <hypha/companions/node_state.h>

HYPHA_LOG_MODULE_INIT("shape_estimation")

#include "autoware_shape_estimation/shape_estimation_node.h"

#include <tf2/utils.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cmath>
#include <optional>
#include <utility>

namespace autoware_shape_estimation {

namespace {

using Label = autoware_perception_msgs::ObjectClassification;

// upstream's get_label and label_is_vehicle
Label::_label_type getLabel(const std::vector<autoware_perception_msgs::ObjectClassification>& classification)
{
    if (classification.empty()) {
        return Label::UNKNOWN;
    }
    return classification.front().label;
}

bool labelIsVehicle(const Label::_label_type& label)
{
    return Label::CAR == label || Label::TRUCK == label || Label::BUS == label || Label::TRAILER == label;
}

}  // namespace

// The parameters of the constructor of ShapeEstimationNode (shape_estimation_node.cpp), by their names.
ShapeEstimationNode::ShapeEstimationNode()
: use_vehicle_reference_yaw_(hypha::config().required<bool>("use_vehicle_reference_yaw")),
  use_vehicle_reference_shape_size_(hypha::config().required<bool>("use_vehicle_reference_shape_size")),
  fix_filtered_objects_label_to_unknown_(hypha::config().required<bool>("fix_filtered_objects_label_to_unknown")),
  diagnostic_updater_(diagnostics, hypha::config("node").optional<std::string>("name", std::string("shape_estimation")))
{
    const bool use_corrector = hypha::config().required<bool>("use_corrector");
    const bool use_filter = hypha::config().required<bool>("use_filter");
    const bool use_boost_bbox_optimizer = hypha::config().required<bool>("use_boost_bbox_optimizer");
    HYPHA_LOG_INFO("using boost shape estimation : {}", use_boost_bbox_optimizer);
    estimator_ = std::make_unique<autoware::shape_estimation::ShapeEstimator>(use_corrector, use_filter, use_boost_bbox_optimizer);

    diagnostic_updater_.setHardwareID("shape_estimation");
    diagnostic_updater_.setPeriod(1.0);
    diagnostic_updater_.add("status", this, &ShapeEstimationNode::statusDiagnostics);
    stop_watch_.tic("cyclic_time");
    stop_watch_.tic("processing_time");
}

void ShapeEstimationNode::setup(hypha::Node&)
{
    this->setTrigger(this->input);
}

hypha::State ShapeEstimationNode::step(const hypha::CycleTime& time)
{
    for (const Objects& message : input.samples()) {
        callback(message, time);
    }
    diagnostic_updater_.update(time.now);
    return hypha::companions::stateOf(input, "set of objects");
}

void ShapeEstimationNode::callback(const Objects& input_msg, const hypha::CycleTime& time)
{
    using autoware::shape_estimation::ReferenceShapeSizeInfo;
    using autoware::shape_estimation::ReferenceYawInfo;

    stop_watch_.toc("processing_time", true);

    // Guard
    if (!objects.hasSubscribers()) {
        return;
    }

    // Create output msg
    Objects output_msg;
    output_msg.header = input_msg.header;

    // Estimate shape for each object and pack msg
    for (const auto& feature_object : input_msg.feature_objects) {
        const auto& object = feature_object.object;
        const auto  label = getLabel(object.classification);
        const auto  is_vehicle = labelIsVehicle(label);
        const auto& feature = feature_object.feature;
        if (feature.cluster.data.empty()) {
            continue;
        }

        // convert ros to pcl
        pcl::PointCloud<pcl::PointXYZ>::Ptr cluster(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(feature.cluster, *cluster);

        // estimate shape and pose
        autoware_perception_msgs::Shape shape;
        geometry_msgs::Pose             pose;
        boost::optional<ReferenceYawInfo>      ref_yaw_info = boost::none;
        boost::optional<ReferenceShapeSizeInfo> ref_shape_size_info = boost::none;
        boost::optional<geometry_msgs::Pose>   ref_pose = boost::none;
        if (use_vehicle_reference_yaw_ && is_vehicle) {
            // hypha port: autoware_utils::deg2rad(10)
            ref_yaw_info = ReferenceYawInfo{
                static_cast<float>(tf2::getYaw(object.kinematics.pose_with_covariance.pose.orientation)), 10.0 * M_PI / 180.0};
        }
        if (use_vehicle_reference_shape_size_ && is_vehicle) {
            ref_shape_size_info = ReferenceShapeSizeInfo{object.shape, ReferenceShapeSizeInfo::Mode::Min};
        }
        const bool estimated_success =
            estimator_->estimateShapeAndPose(label, *cluster, ref_yaw_info, ref_shape_size_info, ref_pose, shape, pose);

        // If the shape estimation fails, change to Unknown object.
        if (!fix_filtered_objects_label_to_unknown_ && !estimated_success) {
            ++failed_;
            continue;
        }
        output_msg.feature_objects.push_back(feature_object);
        if (!estimated_success) {
            ++failed_;
            output_msg.feature_objects.back().object.classification.front().label = Label::UNKNOWN;
        } else {
            ++estimated_;
        }
        output_msg.feature_objects.back().object.shape = shape;
        output_msg.feature_objects.back().object.kinematics.pose_with_covariance.pose = pose;
    }

    objects.send(output_msg);

    Float64Stamped message;
    message.stamp = time.stamp;
    message.data = stop_watch_.toc("cyclic_time", true);
    debug_cyclic_time_ms.send(message);
    message.data = stop_watch_.toc("processing_time", true);
    debug_processing_time_ms.send(message);
}

void ShapeEstimationNode::statusDiagnostics(hypha::DiagnosticStatusWrapper& status)
{
    status.add("objects_estimated", static_cast<int64_t>(estimated_));
    status.add("objects_not_estimated", static_cast<int64_t>(failed_));
    status.summary(diagnostic_msgs::DiagnosticStatus::OK, "OK");
}

}  // namespace autoware_shape_estimation
