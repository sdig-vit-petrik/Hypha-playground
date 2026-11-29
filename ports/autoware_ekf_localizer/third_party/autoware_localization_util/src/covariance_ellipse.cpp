// Copyright 2024 Autoware Foundation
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

#include <autoware/localization_util/covariance_ellipse.hpp>
#include <tf2/utils.hpp>


#include <algorithm>

namespace autoware::localization_util
{

Ellipse calculate_xy_ellipse(
  const geometry_msgs::msg::PoseWithCovariance & pose_with_covariance, const double scale)
{
  // input geometry_msgs::PoseWithCovariance contain 6x6 matrix
  Eigen::Matrix2d xy_covariance;
  const auto cov = pose_with_covariance.covariance;
  xy_covariance(0, 0) = cov[0 * 6 + 0];
  xy_covariance(0, 1) = cov[0 * 6 + 1];
  xy_covariance(1, 0) = cov[1 * 6 + 0];
  xy_covariance(1, 1) = cov[1 * 6 + 1];

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eigensolver(xy_covariance);

  Ellipse ellipse;

  // eigen values and vectors are sorted in ascending order
  ellipse.long_radius = scale * std::sqrt(eigensolver.eigenvalues()(1));
  ellipse.short_radius = scale * std::sqrt(eigensolver.eigenvalues()(0));

  // principal component vector
  const Eigen::Vector2d pc_vector = eigensolver.eigenvectors().col(1);
  ellipse.yaw = std::atan2(pc_vector.y(), pc_vector.x());

  // ellipse size along lateral direction (body-frame)
  ellipse.P = xy_covariance;
  const double yaw_vehicle = tf2::getYaw(pose_with_covariance.pose.orientation);
  const Eigen::Matrix2d & p_inv = ellipse.P.inverse();
  Eigen::MatrixXd e(2, 1);
  e(0, 0) = std::cos(yaw_vehicle);
  e(1, 0) = std::sin(yaw_vehicle);
  const double d = std::sqrt((e.transpose() * p_inv * e)(0, 0) / p_inv.determinant());
  ellipse.size_lateral_direction = scale * d;

  return ellipse;
}

// hypha port: create_ellipse_marker is not here (UPSTREAM.md, edit 4)

}  // namespace autoware::localization_util
