// Copyright 2020 Tier IV, Inc.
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

// hypha port: the GNSS poser of autoware_gnss_poser without its rclcpp node (UPSTREAM.md, "The core").

#include "gnss_poser.hpp"

#include <autoware/geography_utils/height.hpp>
#include <autoware/geography_utils/projection.hpp>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::gnss_poser
{
namespace
{
// hypha port: tf2::Transform of the poses, as Eigen's Isometry3d (UPSTREAM.md, edit 2). tf2 reads the rotation of a
// quaternion that is not a unit one as its direction; so does normalized().
Eigen::Isometry3d to_transform(const geometry_msgs::msg::Pose & pose)
{
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.linear() =
    Eigen::Quaterniond(
      pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z)
      .normalized()
      .toRotationMatrix();
  transform.translation() = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  return transform;
}

Eigen::Isometry3d to_transform(const geometry_msgs::msg::Transform & message)
{
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.linear() =
    Eigen::Quaterniond(
      message.rotation.w, message.rotation.x, message.rotation.y, message.rotation.z)
      .normalized()
      .toRotationMatrix();
  transform.translation() =
    Eigen::Vector3d(message.translation.x, message.translation.y, message.translation.z);
  return transform;
}
}  // namespace

GnssPosePubMethod GNSSPoser::to_gnss_pose_pub_method(const int value)
{
  switch (value) {
    case 0:
      return GnssPosePubMethod::Instant;
    case 1:
      return GnssPosePubMethod::Average;
    case 2:
      return GnssPosePubMethod::Median;
    default:
      throw std::invalid_argument(
        "gnss_pose_pub_method must be 0 (instant), 1 (average) or 2 (median), got " +
        std::to_string(value));
  }
}

GNSSPoser::GNSSPoser(const Parameters & parameters)
: base_frame_(parameters.base_frame),
  map_frame_(parameters.map_frame),
  use_gnss_ins_orientation_(parameters.use_gnss_ins_orientation),
  gnss_pose_pub_method_(to_gnss_pose_pub_method(parameters.gnss_pose_pub_method))
{
  // Set up position buffer
  const int buff_epoch = parameters.buff_epoch;
  if (buff_epoch < 1) {
    throw std::invalid_argument("buff_epoch must be at least 1, got " + std::to_string(buff_epoch));
  }
  position_buffer_.set_capacity(buff_epoch);
}

void GNSSPoser::callback_map_projector_info(const autoware_map_msgs::msg::MapProjectorInfo & msg)
{
  projector_info_ = msg;
  received_map_projector_info_ = true;
}

GNSSPoser::Result GNSSPoser::callback_nav_sat_fix(
  const sensor_msgs::msg::NavSatFix & nav_sat_fix_msg,
  const autoware_sensing_msgs::msg::GnssInsOrientationStamped & orientation_stamped,
  const BaseInGnss & base_in_gnss)
{
  Result result{Outcome::Posed, std::nullopt, std::nullopt, std::nullopt};

  // Return immediately if map_projector_info has not been received yet.
  if (!received_map_projector_info_) {
    result.outcome = Outcome::NoProjectorInfo;
    return result;
  }

  if (projector_info_.projector_type == autoware_map_msgs::msg::MapProjectorInfo::LOCAL) {
    result.outcome = Outcome::LocalProjector;
    return result;
  }

  // check fixed topic
  const bool is_status_fixed = is_fixed(nav_sat_fix_msg.status);

  // publish is_fixed topic
  autoware_internal_debug_msgs::msg::BoolStamped is_fixed_msg;
  is_fixed_msg.stamp = nav_sat_fix_msg.header.stamp;
  is_fixed_msg.data = is_status_fixed;
  result.fixed = is_fixed_msg;

  if (!is_status_fixed) {
    result.outcome = Outcome::NotFixed;
    return result;
  }

  // get position
  geographic_msgs::msg::GeoPoint gps_point;
  gps_point.latitude = nav_sat_fix_msg.latitude;
  gps_point.longitude = nav_sat_fix_msg.longitude;
  gps_point.altitude = nav_sat_fix_msg.altitude;
  geometry_msgs::msg::Point position =
    autoware::geography_utils::project_forward(gps_point, projector_info_);
  position.z = autoware::geography_utils::convert_height(
    position.z, gps_point.latitude, gps_point.longitude,
    autoware_map_msgs::msg::MapProjectorInfo::WGS84, projector_info_.vertical_datum);

  geometry_msgs::msg::Pose gnss_antenna_pose{};

  // publish pose immediately
  if (gnss_pose_pub_method_ == GnssPosePubMethod::Instant) {
    gnss_antenna_pose.position = position;
  } else {
    // fill position buffer
    position_buffer_.push_front(position);
    if (!position_buffer_.full()) {
      result.outcome = Outcome::Buffering;
      return result;
    }
    // publish average pose or median pose of position buffer
    gnss_antenna_pose.position = (gnss_pose_pub_method_ == GnssPosePubMethod::Average)
                                   ? get_average_position(position_buffer_)
                                   : get_median_position(position_buffer_);
  }

  // calc gnss antenna orientation
  geometry_msgs::msg::Quaternion orientation;
  if (use_gnss_ins_orientation_) {
    orientation = orientation_stamped.orientation.orientation;
  } else {
    if (!has_prev_position_) {
      prev_position_ = gnss_antenna_pose.position;
      has_prev_position_ = true;
    }
    orientation = get_quaternion_by_position_difference(gnss_antenna_pose.position, prev_position_);
    prev_position_ = gnss_antenna_pose.position;
  }

  gnss_antenna_pose.orientation = orientation;

  const Eigen::Isometry3d tf_map2gnss_antenna = to_transform(gnss_antenna_pose);

  // get TF from gnss_antenna to base_link
  const std::string gnss_frame = nav_sat_fix_msg.header.frame_id;
  const Eigen::Isometry3d tf_gnss_antenna2base_link =
    to_transform(base_in_gnss(gnss_frame, nav_sat_fix_msg.header.stamp));

  // transform pose from gnss_antenna(in map frame) to base_link(in map frame)
  const Eigen::Isometry3d tf_map2base_link = tf_map2gnss_antenna * tf_gnss_antenna2base_link;

  geometry_msgs::msg::PoseStamped gnss_base_pose_msg;
  gnss_base_pose_msg.header.stamp = nav_sat_fix_msg.header.stamp;
  gnss_base_pose_msg.header.frame_id = map_frame_;
  {
    // tf2::toMsg(tf2::Transform, Pose)
    const Eigen::Quaterniond rotation(tf_map2base_link.rotation());
    gnss_base_pose_msg.pose.position.x = tf_map2base_link.translation().x();
    gnss_base_pose_msg.pose.position.y = tf_map2base_link.translation().y();
    gnss_base_pose_msg.pose.position.z = tf_map2base_link.translation().z();
    gnss_base_pose_msg.pose.orientation.x = rotation.x();
    gnss_base_pose_msg.pose.orientation.y = rotation.y();
    gnss_base_pose_msg.pose.orientation.z = rotation.z();
    gnss_base_pose_msg.pose.orientation.w = rotation.w();
  }

  // publish gnss_base_link pose in map frame
  result.pose = gnss_base_pose_msg;

  // publish gnss_base_link pose_cov in map frame
  geometry_msgs::msg::PoseWithCovarianceStamped gnss_base_pose_cov_msg;
  gnss_base_pose_cov_msg.header = gnss_base_pose_msg.header;
  gnss_base_pose_cov_msg.pose.pose = gnss_base_pose_msg.pose;
  constexpr std::size_t diagonal_stride = 7;
  gnss_base_pose_cov_msg.pose.covariance[diagonal_stride * 0] =
    can_get_covariance(nav_sat_fix_msg) ? nav_sat_fix_msg.position_covariance[0] : 10.0;
  gnss_base_pose_cov_msg.pose.covariance[diagonal_stride * 1] =
    can_get_covariance(nav_sat_fix_msg) ? nav_sat_fix_msg.position_covariance[4] : 10.0;
  gnss_base_pose_cov_msg.pose.covariance[diagonal_stride * 2] =
    can_get_covariance(nav_sat_fix_msg) ? nav_sat_fix_msg.position_covariance[8] : 10.0;

  if (use_gnss_ins_orientation_) {
    gnss_base_pose_cov_msg.pose.covariance[diagonal_stride * 3] =
      std::pow(orientation_stamped.orientation.rmse_rotation_x, 2);
    gnss_base_pose_cov_msg.pose.covariance[diagonal_stride * 4] =
      std::pow(orientation_stamped.orientation.rmse_rotation_y, 2);
    gnss_base_pose_cov_msg.pose.covariance[diagonal_stride * 5] =
      std::pow(orientation_stamped.orientation.rmse_rotation_z, 2);
  } else {
    gnss_base_pose_cov_msg.pose.covariance[diagonal_stride * 3] = 0.1;
    gnss_base_pose_cov_msg.pose.covariance[diagonal_stride * 4] = 0.1;
    gnss_base_pose_cov_msg.pose.covariance[diagonal_stride * 5] = 1.0;
  }

  result.pose_cov = gnss_base_pose_cov_msg;
  return result;
}

bool GNSSPoser::is_fixed(const sensor_msgs::msg::NavSatStatus & nav_sat_status_msg)
{
  return nav_sat_status_msg.status >= sensor_msgs::msg::NavSatStatus::STATUS_FIX;
}

bool GNSSPoser::can_get_covariance(const sensor_msgs::msg::NavSatFix & nav_sat_fix_msg)
{
  return nav_sat_fix_msg.position_covariance_type >
         sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
}

geometry_msgs::msg::Point GNSSPoser::get_median_position(
  const boost::circular_buffer<geometry_msgs::msg::Point> & position_buffer)
{
  auto get_median = [](std::vector<double> array) {
    std::sort(std::begin(array), std::end(array));
    const size_t median_index = array.size() / 2;
    double median = (array.size() % 2)
                      ? (array.at(median_index))
                      : ((array.at(median_index) + array.at(median_index - 1)) / 2);
    return median;
  };

  std::vector<double> array_x;
  std::vector<double> array_y;
  std::vector<double> array_z;
  for (const auto & position : position_buffer) {
    array_x.push_back(position.x);
    array_y.push_back(position.y);
    array_z.push_back(position.z);
  }

  geometry_msgs::msg::Point median_point;
  median_point.x = get_median(array_x);
  median_point.y = get_median(array_y);
  median_point.z = get_median(array_z);
  return median_point;
}

geometry_msgs::msg::Point GNSSPoser::get_average_position(
  const boost::circular_buffer<geometry_msgs::msg::Point> & position_buffer)
{
  std::vector<double> array_x;
  std::vector<double> array_y;
  std::vector<double> array_z;
  for (const auto & position : position_buffer) {
    array_x.push_back(position.x);
    array_y.push_back(position.y);
    array_z.push_back(position.z);
  }

  geometry_msgs::msg::Point average_point;
  average_point.x =
    std::reduce(array_x.begin(), array_x.end()) / static_cast<double>(array_x.size());
  average_point.y =
    std::reduce(array_y.begin(), array_y.end()) / static_cast<double>(array_y.size());
  average_point.z =
    std::reduce(array_z.begin(), array_z.end()) / static_cast<double>(array_z.size());
  return average_point;
}

geometry_msgs::msg::Quaternion GNSSPoser::get_quaternion_by_position_difference(
  const geometry_msgs::msg::Point & point, const geometry_msgs::msg::Point & prev_point)
{
  const double yaw = std::atan2(point.y - prev_point.y, point.x - prev_point.x);
  // hypha port: tf2::Quaternion::setRPY(0, 0, yaw) and tf2::toMsg, as the quaternion of a rotation about z (edit 2)
  geometry_msgs::msg::Quaternion quaternion;
  quaternion.x = 0.0;
  quaternion.y = 0.0;
  quaternion.z = std::sin(yaw * 0.5);
  quaternion.w = std::cos(yaw * 0.5);
  return quaternion;
}

}  // namespace autoware::gnss_poser
