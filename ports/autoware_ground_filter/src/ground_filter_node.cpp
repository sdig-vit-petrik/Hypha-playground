#include <hypha/hypha.h>
#include <hypha/companions/node_state.h>

HYPHA_LOG_MODULE_INIT("ground_filter")

#include "autoware_ground_filter/ground_filter_node.h"

#include <autoware_utils_math/unit_conversion.hpp>

#include <cmath>
#include <optional>

namespace autoware_ground_filter {

namespace {

namespace constraints = hypha::constraints;

float real(const char* key)
{
    return static_cast<float>(hypha::config().required<double>(key));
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
        static_cast<float>(deg2rad(hypha::config().required<double>("global_slope_max_angle_deg")));
    param_.local_slope_max_angle_rad =
        static_cast<float>(deg2rad(hypha::config().required<double>("local_slope_max_angle_deg")));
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

hypha::State GroundFilterNode::step(const hypha::CycleTime&)
{
    for (const PointCloud2ConstPtr& cloud : this->input.samples()) {
        this->inputCallback(cloud);
    }
    return hypha::companions::stateOf(this->input, "cloud");
}

void GroundFilterNode::inputCallback(const PointCloud2ConstPtr& cloud)
{
    // The non-ground points are written in place, into a loan of the output (memory of its own when no slot is free): they are
    // at most the input's, and the send takes the bytes written. A cloud the filter refuses is logged and sends nothing.
    PointCloud2 head;
    head.header = cloud->header;
    head.fields = cloud->fields;
    static_cast<void>(output.sendInPlace(head, cloud->data.size(), [&](hypha::Loan<PointCloud2>& loan) -> std::optional<size_t> {
        if (auto written = ground_filter_->filter(cloud, loan.message(), loan.data()); !written) {
            HYPHA_LOG_ERROR("[input_callback] {}", written.error());
            return std::nullopt;
        }
        return loan.message().row_step;
    }));
}

}  // namespace autoware_ground_filter
