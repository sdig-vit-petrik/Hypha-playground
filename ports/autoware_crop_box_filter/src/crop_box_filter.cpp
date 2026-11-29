// Copyright 2026 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "crop_box_filter.hpp"

// hypha port: tf2_eigen is not in the SDK; transform_to_eigen below is tf2::transformToEigen.

#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <sstream>
// hypha port: the exception of an output buffer that is too small (edit 4).
#include <stdexcept>
#include <string>

namespace autoware::crop_box_filter
{

// hypha port: transform_to_eigen(geometry_msgs::msg::TransformStamped), the rotation as the quaternion gives it.
static Eigen::Isometry3d transform_to_eigen(const geometry_msgs::msg::TransformStamped & transform)
{
  const auto & t = transform.transform.translation;
  const auto & r = transform.transform.rotation;
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.linear() = Eigen::Quaterniond(r.w, r.x, r.y, r.z).normalized().toRotationMatrix();
  result.translation() = Eigen::Vector3d(t.x, t.y, t.z);
  return result;
}

template <typename Cloud>
static ValidationResult validate_xyz_fields(const Cloud & cloud)
{
  bool has_x = false;
  bool has_y = false;
  bool has_z = false;

  for (const auto & field : cloud.fields) {
    if (field.datatype != sensor_msgs::msg::PointField::FLOAT32) {
      continue;
    }

    if (field.name == "x") {
      has_x = true;
    } else if (field.name == "y") {
      has_y = true;
    } else if (field.name == "z") {
      has_z = true;
    }

    if (has_x && has_y && has_z) break;
  }

  if (!has_x || !has_y || !has_z) {
    return {false, "The pointcloud does not have the required x, y, z FLOAT32 fields."};
  }
  return {true, ""};
}

template <typename Cloud>
static ValidationResult validate_data_size(const Cloud & cloud)
{
  if (static_cast<std::size_t>(cloud.width) * cloud.height * cloud.point_step > cloud.data.size()) {
    std::ostringstream oss;
    oss << "Invalid PointCloud (data.size = " << cloud.data.size() << ", width = " << cloud.width
        << ", height = " << cloud.height << ", step = " << cloud.point_step << ") with stamp "
        // hypha port: the time stamp of the SDK has secs and nsecs (ROS 1), not sec and nanosec
        << cloud.header.stamp.secs + cloud.header.stamp.nsecs * 1e-9 << ", and frame "
        << cloud.header.frame_id << " received!";
    return {false, oss.str()};
  }
  return {true, ""};
}

template <typename Cloud>
ValidationResult validate_pointcloud2(const Cloud & cloud)
{
  const ValidationResult xyz_validation_result = validate_xyz_fields(cloud);
  if (!xyz_validation_result.is_valid) {
    return xyz_validation_result;
  }
  const ValidationResult data_size_validation_result = validate_data_size(cloud);
  if (!data_size_validation_result.is_valid) {
    return data_size_validation_result;
  }
  return {true, ""};
}

geometry_msgs::msg::PolygonStamped generate_crop_box_polygon(
  const CropBoxParam & param, const std::string & frame_id,
  const builtin_interfaces::msg::Time & stamp)
{
  auto generate_point = [](double x, double y, double z) {
    geometry_msgs::msg::Point32 point;
    point.x = static_cast<float>(x);
    point.y = static_cast<float>(y);
    point.z = static_cast<float>(z);
    return point;
  };

  const double x1 = param.max_x;
  const double x2 = param.min_x;
  const double x3 = param.min_x;
  const double x4 = param.max_x;

  const double y1 = param.max_y;
  const double y2 = param.max_y;
  const double y3 = param.min_y;
  const double y4 = param.min_y;

  const double z1 = param.min_z;
  const double z2 = param.max_z;

  geometry_msgs::msg::PolygonStamped polygon_msg;
  polygon_msg.header.frame_id = frame_id;
  polygon_msg.header.stamp = stamp;
  polygon_msg.polygon.points.push_back(generate_point(x1, y1, z1));
  polygon_msg.polygon.points.push_back(generate_point(x2, y2, z1));
  polygon_msg.polygon.points.push_back(generate_point(x3, y3, z1));
  polygon_msg.polygon.points.push_back(generate_point(x4, y4, z1));
  polygon_msg.polygon.points.push_back(generate_point(x1, y1, z1));

  polygon_msg.polygon.points.push_back(generate_point(x1, y1, z2));

  polygon_msg.polygon.points.push_back(generate_point(x2, y2, z2));
  polygon_msg.polygon.points.push_back(generate_point(x2, y2, z1));
  polygon_msg.polygon.points.push_back(generate_point(x2, y2, z2));

  polygon_msg.polygon.points.push_back(generate_point(x3, y3, z2));
  polygon_msg.polygon.points.push_back(generate_point(x3, y3, z1));
  polygon_msg.polygon.points.push_back(generate_point(x3, y3, z2));

  polygon_msg.polygon.points.push_back(generate_point(x4, y4, z2));
  polygon_msg.polygon.points.push_back(generate_point(x4, y4, z1));
  polygon_msg.polygon.points.push_back(generate_point(x4, y4, z2));

  polygon_msg.polygon.points.push_back(generate_point(x1, y1, z2));

  return polygon_msg;
}

CropBoxFilter::CropBoxFilter(const CropBoxFilterConfig & config) : config_(config)
{
  if (config_.preprocess_transform) {
    const auto eigen_transform = transform_to_eigen(config_.preprocess_transform.value());
    eigen_transform_preprocess_ = eigen_transform.matrix().cast<float>();
    output_frame_id_ = config_.preprocess_transform->header.frame_id;
  }
  if (config_.postprocess_transform) {
    const auto eigen_transform = transform_to_eigen(config_.postprocess_transform.value());
    eigen_transform_postprocess_ = eigen_transform.matrix().cast<float>();
    output_frame_id_ = config_.postprocess_transform->header.frame_id;
  }
}

// hypha port: the offset of a field, which the output iterators of filter() found (edit 4).
static size_t field_offset(const PointCloud2 & cloud, const std::string & name)
{
  for (const auto & field : cloud.fields) {
    if (field.name == name) {
      return field.offset;
    }
  }
  throw std::runtime_error("Field " + name + " does not exist");
}

template <typename Cloud>
CropBoxFilterResult CropBoxFilter::filter(const Cloud & cloud) const
{
  CropBoxFilterResult result;
  auto & output = result.pointcloud;
  // hypha port: the points are written by the overload below, into the message's bytes (edit 4).
  output.data.resize(cloud.data.size());
  result.skipped_nan_count = filter(cloud, output, std::as_writable_bytes(std::span(output.data)));
  output.data.resize(output.row_step);
  return result;
}

// hypha port: the body of filter() above, which writes the points into `data` (edit 4).
template <typename Cloud>
int CropBoxFilter::filter(const Cloud & cloud, PointCloud2 & output, std::span<std::byte> data) const
{
  // hypha port: the count of the points with a NaN, which the result held (edit 4).
  int skipped_nan_count = 0;
  // hypha port: the output's buffer was resized to the input's (edit 4).
  if (data.size() < cloud.data.size()) {
    throw std::length_error("crop box filter: the output buffer is smaller than the input cloud");
  }

  // set up minimum output metadata required for creating iterators
  output.fields = cloud.fields;
  output.point_step = cloud.point_step;

  // hypha port: the offsets at which the output iterators of x, y and z wrote (edit 4).
  const size_t output_x = field_offset(output, "x");
  const size_t output_y = field_offset(output, "y");
  const size_t output_z = field_offset(output, "z");

  size_t output_size = 0;

  // create input iterators for reading coordinates
  sensor_msgs::PointCloud2ConstIterator<float> input_x(cloud, "x");
  sensor_msgs::PointCloud2ConstIterator<float> input_y(cloud, "y");
  sensor_msgs::PointCloud2ConstIterator<float> input_z(cloud, "z");

  for (size_t point_index = 0; input_x != input_x.end();
       ++input_x, ++input_y, ++input_z, ++point_index) {
    Eigen::Vector4f point;
    point[0] = *input_x;
    point[1] = *input_y;
    point[2] = *input_z;
    point[3] = 1;

    if (!std::isfinite(point[0]) || !std::isfinite(point[1]) || !std::isfinite(point[2])) {
      // hypha port: the count of the result (edit 4).
      skipped_nan_count++;
      continue;
    }

    const Eigen::Vector4f point_preprocessed = eigen_transform_preprocess_ * point;

    bool point_is_inside =
      point_preprocessed[2] > config_.param.min_z && point_preprocessed[2] < config_.param.max_z &&
      point_preprocessed[1] > config_.param.min_y && point_preprocessed[1] < config_.param.max_y &&
      point_preprocessed[0] > config_.param.min_x && point_preprocessed[0] < config_.param.max_x;

    if (
      (!config_.keep_outside_box && point_is_inside) ||
      (config_.keep_outside_box && !point_is_inside)) {
      const size_t global_offset = point_index * cloud.point_step;

      // hypha port: into data (edit 4).
      memcpy(&data[output_size], &cloud.data[global_offset], cloud.point_step);

      const Eigen::Vector4f point_output = eigen_transform_postprocess_ * point_preprocessed;
      // hypha port: x, y and z at their offsets in the point, as the output iterators wrote them (edit 4).
      memcpy(&data[output_size + output_x], &point_output[0], sizeof(float));
      memcpy(&data[output_size + output_y], &point_output[1], sizeof(float));
      memcpy(&data[output_size + output_z], &point_output[2], sizeof(float));
      output_size += cloud.point_step;
    }
  }

  output.header.frame_id = output_frame_id_.value_or(cloud.header.frame_id);
  output.header.stamp = cloud.header.stamp;
  output.height = 1;
  output.is_bigendian = cloud.is_bigendian;
  output.is_dense = cloud.is_dense;
  // hypha port: the size of the points written, not of the output's data (edit 4).
  output.width = static_cast<uint32_t>(output_size / output.height / output.point_step);
  output.row_step = static_cast<uint32_t>(output_size / output.height);

  // hypha port: the count the result held (edit 4).
  return skipped_nan_count;
}

// hypha port: the instantiations of the templates above.
template ValidationResult validate_pointcloud2<PointCloud2>(const PointCloud2 &);
template ValidationResult validate_pointcloud2<hypha::View<PointCloud2>>(const hypha::View<PointCloud2> &);
template CropBoxFilterResult CropBoxFilter::filter<PointCloud2>(const PointCloud2 &) const;
template CropBoxFilterResult CropBoxFilter::filter<hypha::View<PointCloud2>>(const hypha::View<PointCloud2> &) const;
template int CropBoxFilter::filter<hypha::View<PointCloud2>>(
  const hypha::View<PointCloud2> &, PointCloud2 &, std::span<std::byte>) const;

}  // namespace autoware::crop_box_filter
