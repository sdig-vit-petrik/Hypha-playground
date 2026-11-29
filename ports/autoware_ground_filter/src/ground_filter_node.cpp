#include <hypha/hypha.h>

HYPHA_LOG_MODULE_INIT("ground_filter")

#include "autoware_ground_filter/ground_filter_node.h"

#include <autoware_utils_math/unit_conversion.hpp>

#include <cmath>

namespace autoware_ground_filter {

namespace {

namespace constraints = hypha::constraints;

float real(const char* key)
{
    return static_cast<float>(hypha::config().required<double>(key, constraints::finite()));
}

}  // namespace

// The parameters of GroundFilterComponent's constructor (ground_filter_node.cpp), by their names.
GroundFilterNode::GroundFilterNode()
{
    using autoware_utils_math::deg2rad;
    param_.elevation_grid_mode = hypha::config().required<bool>("elevation_grid_mode");

    param_.radial_divider_angle_rad =
        static_cast<float>(deg2rad(hypha::config().required<double>("radial_divider_angle_deg", constraints::positive())));
    param_.global_slope_max_angle_rad =
        static_cast<float>(deg2rad(hypha::config().required<double>("global_slope_max_angle_deg", constraints::finite())));
    param_.local_slope_max_angle_rad =
        static_cast<float>(deg2rad(hypha::config().required<double>("local_slope_max_angle_deg", constraints::finite())));
    param_.split_points_distance_tolerance = real("split_points_distance_tolerance");

    // the vehicle: upstream's VehicleInfoUtils(*this).getVehicleInfo()
    param_.wheel_base_m = static_cast<float>(hypha::config().required<double>("wheel_base_m", constraints::positive()));
    param_.vehicle_height_m =
        static_cast<float>(hypha::config().required<double>("vehicle_height_m", constraints::positive()));

    param_.use_virtual_ground_point = hypha::config().required<bool>("use_virtual_ground_point");
    param_.split_height_distance = real("split_height_distance");

    param_.use_recheck_ground_cluster = hypha::config().required<bool>("use_recheck_ground_cluster");
    param_.use_lowest_point = hypha::config().required<bool>("use_lowest_point");
    param_.detection_range_z_max = real("detection_range_z_max");
    // low_priority_region_x is read by upstream's node into a member that nothing uses; it is kept as a parameter
    static_cast<void>(real("low_priority_region_x"));
    param_.center_pcl_shift = real("center_pcl_shift");
    param_.non_ground_height_threshold = real("non_ground_height_threshold");

    param_.grid_size_m = static_cast<float>(hypha::config().required<double>("grid_size_m", constraints::positive()));
    param_.grid_mode_switch_radius = real("grid_mode_switch_radius");
    param_.ground_grid_buffer_size =
        static_cast<int>(hypha::config().required<int64_t>("ground_grid_buffer_size", constraints::range(1, 1000)));

    ground_filter_ = std::make_unique<autoware::ground_filter::GroundFilter>(param_);
}

void GroundFilterNode::setup(hypha::Node&)
{
    this->setTrigger(this->input);
}

void GroundFilterNode::step(const hypha::CycleTime&)
{
    for (const PointCloud2ConstPtr& cloud : this->input.samples()) {
        this->inputCallback(cloud);
    }
}

void GroundFilterNode::inputCallback(const PointCloud2ConstPtr& cloud)
{
    // The non-ground points are written into a loan of the output: they are at most the input's, and the send shrinks the
    // loan to those written. When the output has no slot free, a message as before.
    PointCloud2 head;
    head.header = cloud->header;
    head.fields = cloud->fields;
    if (auto loan = output.loan(std::move(head), cloud->data.size())) {
        if (auto written = ground_filter_->filter(cloud, loan->message(), loan->data()); !written) {
            HYPHA_LOG_ERROR("[input_callback] {}", written.error());
            return;
        }
        const size_t used = loan->message().row_step;
        output.send(std::move(*loan), used);
        return;
    }
    // Call filter function for core logic
    auto result = ground_filter_->filter(cloud);
    if (!result) {
        HYPHA_LOG_ERROR("[input_callback] {}", result.error());
        return;
    }
    output.send(std::move(result.value()));
}

}  // namespace autoware_ground_filter
