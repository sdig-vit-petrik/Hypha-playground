#include <hypha/hypha.h>

HYPHA_LOG_MODULE_INIT("pointcloud_based_occupancy_grid_map")

#include "autoware_probabilistic_occupancy_grid_map/pointcloud_based_occupancy_grid_map_node.h"

#include "autoware/probabilistic_occupancy_grid_map/cost_value/cost_value.hpp"
#include "autoware/probabilistic_occupancy_grid_map/costmap_2d/occupancy_grid_map_fixed.hpp"
#include "autoware/probabilistic_occupancy_grid_map/updater/binary_bayes_filter_updater.hpp"
#include "autoware/probabilistic_occupancy_grid_map/utils/utils.hpp"
#include "autoware/probabilistic_occupancy_grid_map/utils/utils_kernel.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <span>
#include <vector>

namespace autoware_probabilistic_occupancy_grid_map {

namespace {

namespace constraints = hypha::constraints;

using autoware::occupancy_grid_map::costmap_2d::OccupancyGridMapBBFUpdater;
using autoware::occupancy_grid_map::costmap_2d::OccupancyGridMapFixedBlindSpot;

int64_t stampNanos(const hypha_msgs::RosTime& stamp)
{
    return static_cast<int64_t>(stamp.secs) * 1'000'000'000LL + static_cast<int64_t>(stamp.nsecs);
}

/// The parameters of the core are declared by a name that may have a section (`probability_matrix.free_to_free`, as upstream's
/// yaml nests them): the section is a table of the TOML file.
rclcpp::ParameterValue parameter(const std::string& name, rclcpp::ParameterType type)
{
    const auto        dot = name.find('.');
    const std::string section = dot == std::string::npos ? std::string() : name.substr(0, dot);
    const std::string key = dot == std::string::npos ? name : name.substr(dot + 1);
    const auto        configuration = section.empty() ? hypha::config() : hypha::config(section);
    switch (type) {
    case rclcpp::ParameterType::PARAMETER_BOOL:
        return rclcpp::ParameterValue(configuration.required<bool>(key));
    case rclcpp::ParameterType::PARAMETER_INTEGER:
        return rclcpp::ParameterValue(static_cast<int64_t>(configuration.required<int64_t>(key)));
    case rclcpp::ParameterType::PARAMETER_DOUBLE:
        return rclcpp::ParameterValue(configuration.required<double>(key, constraints::finite()));
    case rclcpp::ParameterType::PARAMETER_STRING:
        return rclcpp::ParameterValue(configuration.required<std::string>(key));
    }
    throw hypha::ConfigError("parameter " + name + " has a type that is not supported");
}

/// The probabilities of the matrix are probabilities, and the ratio of the unknown is a ratio of weights.
void checkUpdaterParameters()
{
    for (const char* key : {"occupied_to_occupied", "occupied_to_free", "free_to_free", "free_to_occupied"}) {
        (void)hypha::config("probability_matrix").required<double>(key, constraints::range(0.0, 1.0));
    }
    (void)hypha::config().required<double>("v_ratio", constraints::positive());
}

geometry_msgs::msg::Pose poseOf(const geometry_msgs::TransformStamped& stamped)
{
    geometry_msgs::msg::Pose pose;
    pose.position.x = stamped.transform.translation.x;
    pose.position.y = stamped.transform.translation.y;
    pose.position.z = stamped.transform.translation.z;
    pose.orientation.x = stamped.transform.rotation.x;
    pose.orientation.y = stamped.transform.rotation.y;
    pose.orientation.z = stamped.transform.rotation.z;
    pose.orientation.w = stamped.transform.rotation.w;
    return pose;
}

}  // namespace

PointcloudBasedOccupancyGridMapNode::PointcloudBasedOccupancyGridMapNode()
: map_frame_(hypha::config().required<std::string>("map_frame", constraints::nonempty())),
  base_link_frame_(hypha::config().required<std::string>("base_link_frame", constraints::nonempty())),
  gridmap_origin_frame_(hypha::config().required<std::string>("gridmap_origin_frame", constraints::nonempty())),
  // "" is the frame of the raw cloud, as upstream's default is
  scan_origin_frame_(hypha::config().optional<std::string>("scan_origin_frame", std::string())),
  use_height_filter_(hypha::config("height_filter").required<bool>("use_height_filter")),
  min_height_(hypha::config("height_filter").required<double>("min_height", constraints::finite())),
  max_height_(hypha::config("height_filter").required<double>("max_height", constraints::finite())),
  enable_single_frame_mode_(hypha::config().required<bool>("enable_single_frame_mode")),
  processing_time_tolerance_ms_(hypha::config().required<double>("processing_time_tolerance_ms", constraints::positive())),
  processing_time_consecutive_excess_tolerance_ms_(
      hypha::config().required<double>("processing_time_consecutive_excess_tolerance_ms", constraints::positive())),
  diagnostic_updater_(diagnostics, hypha::config("node").optional<std::string>("name", std::string("pointcloud_based_probabilistic_occupancy_grid_map")))
{
    if (min_height_ > max_height_) {
        throw hypha::ConfigError("height_filter.min_height is above height_filter.max_height");
    }

    const double map_length = hypha::config().required<double>("map_length", constraints::positive());
    const double map_resolution = hypha::config().required<double>("map_resolution", constraints::positive());
    // the grid is one message: its cells and a header have to fit the payload of the output
    const double cells = std::floor(map_length / map_resolution);
    if (cells < 1.0 || cells * cells + 4096.0 > static_cast<double>(hypha::config().required<uint64_t>("grid_max_bytes", constraints::range(1, 1 << 30)))) {
        throw hypha::ConfigError("map_length / map_resolution cells on a side do not fit in grid_max_bytes");
    }

    namespace costmap = autoware::occupancy_grid_map::costmap_2d;
    const std::string updater_type = hypha::config().required<std::string>("updater_type");
    if (updater_type != "binary_bayes_filter") {
        HYPHA_LOG_WARN("specified occupancy grid map updater type [{}] is not found, use binary_bayes_filter", updater_type);
    }
    checkUpdaterParameters();
    occupancy_grid_map_updater_ptr_ =
        std::make_unique<OccupancyGridMapBBFUpdater>(map_length / map_resolution, map_length / map_resolution, map_resolution);

    const std::string grid_map_type = hypha::config().required<std::string>("grid_map_type");
    if (grid_map_type == "OccupancyGridMapProjectiveBlindSpot") {
        // upstream has it; this port does not (UPSTREAM.md): refuse it, rather than make another map than the one that was asked for
        throw hypha::ConfigError("grid_map_type OccupancyGridMapProjectiveBlindSpot is not taken by this port; use OccupancyGridMapFixedBlindSpot");
    }
    if (grid_map_type != "OccupancyGridMapFixedBlindSpot") {
        HYPHA_LOG_WARN("specified occupancy grid map type [{}] is not found, use OccupancyGridMapFixedBlindSpot", grid_map_type);
    }
    (void)hypha::config("OccupancyGridMapFixedBlindSpot").required<double>("distance_margin", constraints::range(0.0, 1.0e6));
    occupancy_grid_map_ptr_ = std::make_unique<OccupancyGridMapFixedBlindSpot>(
        occupancy_grid_map_updater_ptr_->getSizeInCellsX(), occupancy_grid_map_updater_ptr_->getSizeInCellsY(),
        occupancy_grid_map_updater_ptr_->getResolution());

    rclcpp::node_interfaces::NodeParametersInterface parameters(parameter);
    occupancy_grid_map_ptr_->initRosParam(parameters);
    occupancy_grid_map_updater_ptr_->initRosParam(parameters);

    diagnostic_updater_.setHardwareID("pointcloud_based_probabilistic_occupancy_grid_map");
    diagnostic_updater_.setPeriod(1.0);
    diagnostic_updater_.add("status", this, &PointcloudBasedOccupancyGridMapNode::statusDiagnostics);
}

void PointcloudBasedOccupancyGridMapNode::setup(hypha::Node&)
{
    // One trigger, the obstacle cloud: it is made of the raw cloud, so it comes after it; the raw clouds that arrived are read in the
    // same step, in the order of their stamps (a second trigger of another publisher is a step of its own under simulated time).
    this->setTrigger(this->obstacle_pointcloud);
}

void PointcloudBasedOccupancyGridMapNode::step(const hypha::CycleTime& time)
{
    // obstaclePointcloudCallback and rawPointcloudCallback: the cloud is kept, and when the two of a stamp are there, the grid is made.
    // The clouds of this step are taken in the order of their stamps (the raw cloud of a stamp before the obstacle cloud that is made of it).
    struct Arrived
    {
        int64_t                  stamp;
        int                      port;  // 0: raw, 1: obstacle
        const PointCloud2ConstPtr* cloud;
    };
    std::vector<Arrived> arrived;
    for (const PointCloud2ConstPtr& cloud : raw_pointcloud.samples()) {
        arrived.push_back({stampNanos(cloud->header.stamp), 0, &cloud});
    }
    for (const PointCloud2ConstPtr& cloud : obstacle_pointcloud.samples()) {
        arrived.push_back({stampNanos(cloud->header.stamp), 1, &cloud});
    }
    std::stable_sort(arrived.begin(), arrived.end(), [](const Arrived& a, const Arrived& b) {
        return a.stamp != b.stamp ? a.stamp < b.stamp : a.port < b.port;
    });
    for (const Arrived& item : arrived) {
        if (item.port == 0) {
            raw_pointcloud_.fromMsg(**item.cloud);
            has_raw_ = true;
        } else {
            obstacle_pointcloud_.fromMsg(**item.cloud);
            has_obstacle_ = true;
        }
        if (has_raw_ && has_obstacle_ && obstacle_pointcloud_.header.stamp == raw_pointcloud_.header.stamp) {
            this->onPointcloudWithObstacleAndRaw(time);
        }
    }
    diagnostic_updater_.update(time.now);
}

// utils::transformPointcloudAsync: the transform of the cloud at its stamp, then the points turned by it
bool PointcloudBasedOccupancyGridMapNode::transformPointcloud(HostPointCloud2& cloud, const std::string& target_frame)
{
    const auto found =
        transforms.lookup(target_frame, cloud.header.frame_id, hypha::Time::fromNanos(stampNanos(cloud.header.stamp)));
    if (!found) {
        HYPHA_LOG_WARN_THROTTLE(1.0, "Failed to lookup transform: {} to {} ({})", cloud.header.frame_id, target_frame,
                                hypha::name(found.error()));
        return false;
    }
    const auto&              r = found->transform.rotation;
    const Eigen::Quaterniond rotation(r.w, r.x, r.y, r.z);
    const Eigen::Matrix3f    rotation_matrix = rotation.normalized().toRotationMatrix().cast<float>();
    const Eigen::Vector3f    translation(
        static_cast<float>(found->transform.translation.x), static_cast<float>(found->transform.translation.y),
        static_cast<float>(found->transform.translation.z));
    autoware::occupancy_grid_map::utils::transformPointCloud(
        cloud.data.data(), cloud.numPoints(), cloud.point_step, rotation_matrix, translation);
    cloud.header.frame_id = target_frame;
    return true;
}

void PointcloudBasedOccupancyGridMapNode::onPointcloudWithObstacleAndRaw(const hypha::CycleTime& time)
{
    const auto started = std::chrono::steady_clock::now();

    // The points are read as floats at x, y, z (the first three of a point), as the kernels of upstream read them: a cloud that is
    // not laid out so is a cloud of another sensor, and no grid is made of it.
    for (const HostPointCloud2* cloud : {&raw_pointcloud_, &obstacle_pointcloud_}) {
        const bool xyz = cloud->fields.size() >= 3 && cloud->fields[0].name == "x" && cloud->fields[0].offset == 0 &&
                         cloud->fields[1].name == "y" && cloud->fields[1].offset == 4 && cloud->fields[2].name == "z" &&
                         cloud->fields[2].offset == 8 && cloud->fields[0].datatype == sensor_msgs::PointField::FLOAT32 &&
                         cloud->fields[1].datatype == sensor_msgs::PointField::FLOAT32 &&
                         cloud->fields[2].datatype == sensor_msgs::PointField::FLOAT32;
        if (!xyz || cloud->point_step < 12 || cloud->point_step % sizeof(float) != 0 ||
            cloud->numPoints() * cloud->point_step > cloud->data.size()) {
            HYPHA_LOG_ERROR_THROTTLE(1.0, "The cloud of frame {} is not x, y, z float32 points of a whole step: no grid map is made", cloud->header.frame_id);
            ++dropped_;
            return;
        }
    }

    // if scan_origin_frame_ is "", replace it with raw_pointcloud_.header.frame_id
    if (scan_origin_frame_.empty()) {
        scan_origin_frame_ = raw_pointcloud_.header.frame_id;
    }

    // Prepare for applying height filter
    if (use_height_filter_) {
        // Make sure that the frame is base_link
        if (raw_pointcloud_.header.frame_id != base_link_frame_ && !this->transformPointcloud(raw_pointcloud_, base_link_frame_)) {
            ++dropped_;
            return;
        }
        if (obstacle_pointcloud_.header.frame_id != base_link_frame_ &&
            !this->transformPointcloud(obstacle_pointcloud_, base_link_frame_)) {
            ++dropped_;
            return;
        }
        occupancy_grid_map_ptr_->setHeightLimit(min_height_, max_height_);
    } else {
        occupancy_grid_map_ptr_->setHeightLimit(
            -std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity());
    }

    // Get from map to sensor frame pose (utils::getPose: the transform that maps the frame into the map, at the stamp of the raw cloud)
    const hypha::Time at = hypha::Time::fromNanos(stampNanos(raw_pointcloud_.header.stamp));
    const auto        robot = transforms.lookup(map_frame_, base_link_frame_, at);
    const auto        gridmap_origin_transform = transforms.lookup(map_frame_, gridmap_origin_frame_, at);
    const auto        scan_origin_transform = transforms.lookup(map_frame_, scan_origin_frame_, at);
    if (!robot || !gridmap_origin_transform || !scan_origin_transform) {
        const auto& failed = !robot ? robot : (!gridmap_origin_transform ? gridmap_origin_transform : scan_origin_transform);
        HYPHA_LOG_WARN_THROTTLE(1.0, "No transform into {} for the grid map: {}", map_frame_, hypha::name(failed.error()));
        ++dropped_;
        return;
    }
    const geometry_msgs::msg::Pose robot_pose = poseOf(*robot);
    const geometry_msgs::msg::Pose gridmap_origin = poseOf(*gridmap_origin_transform);
    const geometry_msgs::msg::Pose scan_origin = poseOf(*scan_origin_transform);

    {  // create occupancy grid map and publish it
        // Create single frame occupancy grid map
        occupancy_grid_map_ptr_->resetMaps();
        occupancy_grid_map_ptr_->updateOrigin(
            gridmap_origin.position.x - occupancy_grid_map_ptr_->getSizeInMetersX() / 2,
            gridmap_origin.position.y - occupancy_grid_map_ptr_->getSizeInMetersY() / 2);
        occupancy_grid_map_ptr_->updateWithPointCloud(raw_pointcloud_, obstacle_pointcloud_, robot_pose, scan_origin);
    }

    if (enable_single_frame_mode_) {
        this->sendOccupancyGrid(map_frame_, raw_pointcloud_.header.stamp, static_cast<float>(robot_pose.position.z), *occupancy_grid_map_ptr_);
    } else {
        // Update with bayes filter
        occupancy_grid_map_updater_ptr_->update(*occupancy_grid_map_ptr_);
        this->sendOccupancyGrid(map_frame_, raw_pointcloud_.header.stamp, static_cast<float>(robot_pose.position.z), *occupancy_grid_map_updater_ptr_);
    }
    ++grids_;

    const auto   finished = std::chrono::steady_clock::now();
    const double cyclic_time_ms = std::chrono::duration<double, std::milli>(finished - last_cycle_).count();
    const double processing_time_ms = std::chrono::duration<double, std::milli>(finished - started).count();
    last_cycle_ = finished;
    const double pipeline_latency_ms =
        static_cast<double>(stampNanos(time.stamp) - stampNanos(raw_pointcloud_.header.stamp)) * 1e-6;
    Float64Stamped message;
    message.stamp = time.stamp;
    message.data = cyclic_time_ms;
    debug_cyclic_time_ms.send(message);
    message.data = processing_time_ms;
    debug_processing_time_ms.send(message);
    message.data = pipeline_latency_ms;
    debug_pipeline_latency_ms.send(message);

    this->checkProcessingTime(processing_time_ms, time);
}

// OccupancyGridMapToMsgPtr, and the publish: the cells are translated into a loan of the output, where they are sent. When the
// output has no slot free, into a message as before.
void PointcloudBasedOccupancyGridMapNode::sendOccupancyGrid(
    const std::string& frame_id, const hypha_msgs::RosTime& stamp, float robot_pose_z,
    const nav2_costmap_2d::Costmap2D& grid)
{
    OccupancyGrid msg;
    msg.header.frame_id = frame_id;
    msg.header.stamp = stamp;
    msg.info.resolution = static_cast<float>(grid.getResolution());

    msg.info.width = grid.getSizeInCellsX();
    msg.info.height = grid.getSizeInCellsY();

    msg.info.origin.position.x = grid.getOriginX();
    msg.info.origin.position.y = grid.getOriginY();
    msg.info.origin.position.z = robot_pose_z;
    msg.info.origin.orientation.w = 1.0;

    const size_t         cells = static_cast<size_t>(msg.info.width) * msg.info.height;
    const unsigned char* data = grid.getCharMap();
    const auto           translate = [data](std::span<std::byte> out) {
        for (size_t i = 0; i < out.size(); ++i) {
            out[i] = static_cast<std::byte>(autoware::occupancy_grid_map::cost_value::cost_translation_table[data[i]]);
        }
    };
    if (auto loan = occupancy_grid_map.loan(msg, cells)) {
        translate(loan->data());
        occupancy_grid_map.send(std::move(*loan), cells);
        return;
    }
    msg.data.resize(cells);
    translate(std::as_writable_bytes(std::span(msg.data)));
    occupancy_grid_map.send(msg);
}

// checkProcessingTime: the level of the diagnostic from the processing time, and how long it has been over the tolerance
void PointcloudBasedOccupancyGridMapNode::checkProcessingTime(double processing_time_ms, const hypha::CycleTime& time)
{
    const bool within_range = processing_time_ms <= processing_time_tolerance_ms_;
    // Update timestamp when latency is normal
    if (within_range || !last_normal_time_) {
        last_normal_time_ = std::chrono::steady_clock::now();
    }
    // Calculate duration of abnormal latency
    consecutive_excess_ms_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - *last_normal_time_).count();
    last_processing_time_ms_ = processing_time_ms;
    (void)time;

    if (within_range) {
        diagnostic_level_ = diagnostic_msgs::DiagnosticStatus::OK;
        diagnostic_message_ = "[OK] ";
    } else if (consecutive_excess_ms_ > processing_time_consecutive_excess_tolerance_ms_) {
        diagnostic_level_ = diagnostic_msgs::DiagnosticStatus::ERROR;
        diagnostic_message_ = "[ERROR] Processing time exceeded the warning threshold of " + std::to_string(processing_time_tolerance_ms_) +
                              "ms for " + std::to_string(consecutive_excess_ms_ / 1000.0) + "s  (Threshold " +
                              std::to_string(processing_time_consecutive_excess_tolerance_ms_ / 1000.0) + "s)";
    } else {
        diagnostic_level_ = diagnostic_msgs::DiagnosticStatus::WARN;
        diagnostic_message_ = "[WARN] Processing time exceeds the warning threshold of " + std::to_string(processing_time_tolerance_ms_) + " ms.";
    }
}

void PointcloudBasedOccupancyGridMapNode::statusDiagnostics(hypha::DiagnosticStatusWrapper& status)
{
    status.add("processing time(ms)", last_processing_time_ms_);
    status.add("is processing time within threshold", last_processing_time_ms_ <= processing_time_tolerance_ms_);
    status.add("processing time consecutive excess duration(ms)", consecutive_excess_ms_);
    status.add("is processing time consecutive excess duration within threshold",
               consecutive_excess_ms_ <= processing_time_consecutive_excess_tolerance_ms_);
    status.add("grids_published", static_cast<int64_t>(grids_));
    status.add("pairs_dropped", static_cast<int64_t>(dropped_));
    status.summary(diagnostic_level_, diagnostic_message_);
}

}  // namespace autoware_probabilistic_occupancy_grid_map
