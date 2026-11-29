#include <hypha/hypha.h>

HYPHA_LOG_MODULE_INIT("crop_box_filter")

#include "autoware_crop_box_filter/crop_box_filter_node.h"

namespace autoware_crop_box_filter {

namespace {

namespace constraints = hypha::constraints;

float limit(const char* key)
{
    return static_cast<float>(hypha::config().required<double>(key, constraints::finite()));
}

}  // namespace

CropBoxFilterNode::CropBoxFilterNode()
: input_pointcloud_frame_(hypha::config().required<std::string>("input_pointcloud_frame", constraints::nonempty())),
  tf_input_frame_(hypha::config().required<std::string>("input_frame", constraints::nonempty())),
  output_frame_(hypha::config().required<std::string>("output_frame", constraints::nonempty())),
  need_preprocess_(input_pointcloud_frame_ != tf_input_frame_),
  need_postprocess_(tf_input_frame_ != output_frame_)
{
    auto& p = config_.param;
    p.min_x = limit("min_x");
    p.min_y = limit("min_y");
    p.min_z = limit("min_z");
    p.max_x = limit("max_x");
    p.max_y = limit("max_y");
    p.max_z = limit("max_z");
    config_.keep_outside_box = hypha::config().required<bool>("negative");
    crop_box_filter_.emplace(config_);
}

void CropBoxFilterNode::setup(hypha::Node&)
{
    this->setTrigger(this->input);
}

bool CropBoxFilterNode::resolveTransforms()
{
    bool changed = false;
    if (need_preprocess_ && !config_.preprocess_transform) {
        const auto found = transforms.lookupLatest(tf_input_frame_, input_pointcloud_frame_);
        if (found) {
            config_.preprocess_transform = *found;
            changed = true;
        } else {
            HYPHA_LOG_ERROR_THROTTLE(
                5.0, "Cannot get transform from {} to {} ({}). Please check your TF tree.", input_pointcloud_frame_,
                tf_input_frame_, hypha::name(found.error()));
        }
    }
    if (need_postprocess_ && !config_.postprocess_transform) {
        const auto found = transforms.lookupLatest(output_frame_, tf_input_frame_);
        if (found) {
            config_.postprocess_transform = *found;
            changed = true;
        } else {
            HYPHA_LOG_ERROR_THROTTLE(
                5.0, "Cannot get transform from {} to {} ({}). Please check your TF tree.", tf_input_frame_,
                output_frame_, hypha::name(found.error()));
        }
    }
    if (changed) {
        crop_box_filter_.emplace(config_);
    }
    return this->transformsReady();
}

void CropBoxFilterNode::step(const hypha::CycleTime& time)
{
    for (const PointCloud2ConstPtr& cloud : this->input.samples()) {
        this->inputCallback(cloud, time);
    }
}

void CropBoxFilterNode::inputCallback(const PointCloud2ConstPtr& cloud, const hypha::CycleTime& time)
{
    // check whether the pointcloud is valid
    const auto valid = autoware::crop_box_filter::validate_pointcloud2(*cloud);
    if (!valid.is_valid) {
        HYPHA_LOG_ERROR("[input_pointcloud_callback] {}", valid.reason);
        return;
    }
    if (!this->resolveTransforms()) {
        return;
    }

    // The kept points are written into a loan of the output: they are at most the input's, and the send shrinks the loan to
    // those written. When the output has no slot free, a message as before.
    PointCloud2 head;
    head.header.frame_id = crop_box_filter_->output_frame_id().value_or(cloud->header.frame_id);
    head.fields = cloud->fields;
    int skipped_nan_count = 0;
    if (auto loan = output.loan(std::move(head), cloud->data.size())) {
        skipped_nan_count = crop_box_filter_->filter(*cloud, loan->message(), loan->data());
        const size_t used = loan->message().row_step;
        output.send(std::move(*loan), used);
    } else {
        auto filter_result = crop_box_filter_->filter(*cloud);
        skipped_nan_count = filter_result.skipped_nan_count;
        output.send(std::move(filter_result.pointcloud));
    }

    if (skipped_nan_count > 0) {
        HYPHA_LOG_WARN_THROTTLE(1.0, "{} points contained NaN values and have been ignored", skipped_nan_count);
    }

    if (crop_box_polygon.enabled()) {
        auto polygon = autoware::crop_box_filter::generate_crop_box_polygon(config_.param, tf_input_frame_, time.stamp);
        crop_box_polygon.send(polygon);
    }
}

}  // namespace autoware_crop_box_filter
