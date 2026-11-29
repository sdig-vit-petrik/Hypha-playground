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

// hypha port: the GNSS poser of autoware_gnss_poser (src/gnss_poser_node.{hpp,cpp}) without its rclcpp node. The
// functions of the class and the bodies of its callbacks are upstream's, split here from the node that subscribes and
// publishes (UPSTREAM.md, "The core").

#ifndef GNSS_POSER_HPP_
#define GNSS_POSER_HPP_

#include <autoware_internal_debug_msgs/msg/bool_stamped.hpp>
#include <autoware_map_msgs/msg/map_projector_info.hpp>
#include <autoware_sensing_msgs/msg/gnss_ins_orientation_stamped.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include <boost/circular_buffer.hpp>

#include <functional>
#include <optional>
#include <string>

namespace autoware::gnss_poser
{

enum class GnssPosePubMethod { Instant = 0, Average = 1, Median = 2 };

class GNSSPoser
{
public:
  struct Parameters
  {
    std::string base_frame;
    std::string map_frame;
    bool use_gnss_ins_orientation;
    int buff_epoch;
    int gnss_pose_pub_method;
  };

  /// What a fix came to; upstream says it in a throttled log line each.
  enum class Outcome {
    NoProjectorInfo,  ///< map_projector_info has not been received yet
    LocalProjector,   ///< a local projector: no conversion of a GNSS pose
    NotFixed,         ///< the status is below STATUS_FIX; the fixed flag is sent
    Buffering,        ///< the position buffer is not full yet
    Posed             ///< the poses are sent
  };

  struct Result
  {
    Outcome outcome;
    std::optional<autoware_internal_debug_msgs::msg::BoolStamped> fixed;
    std::optional<geometry_msgs::msg::PoseStamped> pose;
    std::optional<geometry_msgs::msg::PoseWithCovarianceStamped> pose_cov;
  };

  /// The transform that maps points of `base_frame` into the frame of the antenna (tf2's lookupTransform(gnss frame,
  /// base frame, stamp)): the identity when the two frames are the same or the lookup fails (upstream's
  /// get_static_transform).
  using BaseInGnss = std::function<geometry_msgs::msg::Transform(
    const std::string & gnss_frame, const builtin_interfaces::msg::Time & stamp)>;

  /// @throws std::invalid_argument for a gnss_pose_pub_method that is not 0, 1 or 2, and a buff_epoch below 1
  explicit GNSSPoser(const Parameters & parameters);

  // callback_map_projector_info
  void callback_map_projector_info(const autoware_map_msgs::msg::MapProjectorInfo & msg);

  // callback_nav_sat_fix, with the orientation (the last message of autoware_orientation; upstream keeps it in a
  // member) and the transform of the antenna to the base as arguments
  Result callback_nav_sat_fix(
    const sensor_msgs::msg::NavSatFix & nav_sat_fix_msg,
    const autoware_sensing_msgs::msg::GnssInsOrientationStamped & orientation, const BaseInGnss & base_in_gnss);

  static GnssPosePubMethod to_gnss_pose_pub_method(int value);
  static bool is_fixed(const sensor_msgs::msg::NavSatStatus & nav_sat_status_msg);
  static bool can_get_covariance(const sensor_msgs::msg::NavSatFix & nav_sat_fix_msg);
  static geometry_msgs::msg::Point get_median_position(
    const boost::circular_buffer<geometry_msgs::msg::Point> & position_buffer);
  static geometry_msgs::msg::Point get_average_position(
    const boost::circular_buffer<geometry_msgs::msg::Point> & position_buffer);
  static geometry_msgs::msg::Quaternion get_quaternion_by_position_difference(
    const geometry_msgs::msg::Point & point, const geometry_msgs::msg::Point & prev_point);

private:
  autoware_map_msgs::msg::MapProjectorInfo projector_info_;
  const std::string base_frame_;
  const std::string map_frame_;
  bool received_map_projector_info_ = false;
  bool use_gnss_ins_orientation_;

  boost::circular_buffer<geometry_msgs::msg::Point> position_buffer_;

  // Previous antenna position used to derive orientation from motion. Owned per instance so the
  // orientation-from-motion path is deterministic and reset on construction.
  geometry_msgs::msg::Point prev_position_;
  bool has_prev_position_ = false;

  GnssPosePubMethod gnss_pose_pub_method_;
};

}  // namespace autoware::gnss_poser

#endif  // GNSS_POSER_HPP_
