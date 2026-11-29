// Copyright 2025 Tier IV, Inc.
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

// hypha port: the tests of the static helpers of GNSSPoser (GNSSPoserHelpersTest of test_gnss_poser_node.cpp), against
// the core without the node (UPSTREAM.md, "Tests").

#include "gnss_poser.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

namespace
{
geometry_msgs::msg::Point makePoint(double x, double y, double z)
{
  geometry_msgs::msg::Point point;
  point.x = x;
  point.y = y;
  point.z = z;
  return point;
}

boost::circular_buffer<geometry_msgs::msg::Point> makePositionBuffer(
  const std::vector<geometry_msgs::msg::Point> & points)
{
  boost::circular_buffer<geometry_msgs::msg::Point> buffer(points.size());
  for (const auto & point : points) {
    buffer.push_back(point);
  }
  return buffer;
}

// hypha port: tf2::Matrix3x3::getRPY of a rotation about z, as the yaw of the quaternion (edit 2)
double yawOf(const geometry_msgs::msg::Quaternion & quaternion)
{
  return std::atan2(
    2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
    1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z));
}
}  // namespace

// Direct unit tests for the pure static helpers of GNSSPoser. Upstream declares the fixture a friend of GNSSPoser so it
// can reach the private static methods without spinning up a node/executor; they are public here (the core has no node).
class GNSSPoserHelpersTest : public ::testing::Test
{
protected:
  static geometry_msgs::msg::Point getMedianPosition(
    const boost::circular_buffer<geometry_msgs::msg::Point> & position_buffer)
  {
    return autoware::gnss_poser::GNSSPoser::get_median_position(position_buffer);
  }

  static geometry_msgs::msg::Point getAveragePosition(
    const boost::circular_buffer<geometry_msgs::msg::Point> & position_buffer)
  {
    return autoware::gnss_poser::GNSSPoser::get_average_position(position_buffer);
  }

  static geometry_msgs::msg::Quaternion getQuaternionByPositionDifference(
    const geometry_msgs::msg::Point & point, const geometry_msgs::msg::Point & prev_point)
  {
    return autoware::gnss_poser::GNSSPoser::get_quaternion_by_position_difference(
      point, prev_point);
  }
};

// Odd-sized buffer: median is the middle element of each coordinate.
TEST_F(GNSSPoserHelpersTest, MedianPositionOddSize)
{
  const auto buffer = makePositionBuffer({
    makePoint(3.0, 30.0, 300.0),
    makePoint(1.0, 10.0, 100.0),
    makePoint(2.0, 20.0, 200.0),
  });

  const auto median = getMedianPosition(buffer);
  EXPECT_DOUBLE_EQ(median.x, 2.0);
  EXPECT_DOUBLE_EQ(median.y, 20.0);
  EXPECT_DOUBLE_EQ(median.z, 200.0);
}

// Even-sized buffer: median averages the two central elements (previously uncovered branch).
TEST_F(GNSSPoserHelpersTest, MedianPositionEvenSize)
{
  const auto buffer = makePositionBuffer({
    makePoint(4.0, 40.0, 400.0),
    makePoint(1.0, 10.0, 100.0),
    makePoint(3.0, 30.0, 300.0),
    makePoint(2.0, 20.0, 200.0),
  });

  // Sorted x: {1,2,3,4} -> median = (2+3)/2 = 2.5; same scaling applies to y and z.
  const auto median = getMedianPosition(buffer);
  EXPECT_DOUBLE_EQ(median.x, 2.5);
  EXPECT_DOUBLE_EQ(median.y, 25.0);
  EXPECT_DOUBLE_EQ(median.z, 250.0);
}

// Average asserts the actual mean values (previously only existence was checked).
TEST_F(GNSSPoserHelpersTest, AveragePositionValues)
{
  const auto buffer = makePositionBuffer({
    makePoint(1.0, 10.0, 100.0),
    makePoint(2.0, 20.0, 200.0),
    makePoint(6.0, 60.0, 600.0),
  });

  const auto average = getAveragePosition(buffer);
  EXPECT_DOUBLE_EQ(average.x, 3.0);
  EXPECT_DOUBLE_EQ(average.y, 30.0);
  EXPECT_DOUBLE_EQ(average.z, 300.0);
}

// Orientation-from-motion across the cardinal directions, plus the identical-points edge case.
TEST_F(GNSSPoserHelpersTest, QuaternionByPositionDifferenceHeadings)
{
  const auto origin = makePoint(0.0, 0.0, 0.0);

  // East: dx>0, dy=0 -> yaw 0.
  EXPECT_NEAR(
    yawOf(getQuaternionByPositionDifference(makePoint(1.0, 0.0, 0.0), origin)), 0.0, 1e-9);

  // North: dy>0, dx=0 -> yaw +PI/2.
  EXPECT_NEAR(
    yawOf(getQuaternionByPositionDifference(makePoint(0.0, 1.0, 0.0), origin)), M_PI / 2.0, 1e-9);

  // West: dx<0, dy=0 -> yaw +-PI.
  EXPECT_NEAR(
    std::abs(yawOf(getQuaternionByPositionDifference(makePoint(-1.0, 0.0, 0.0), origin))), M_PI,
    1e-9);

  // South: dy<0, dx=0 -> yaw -PI/2.
  EXPECT_NEAR(
    yawOf(getQuaternionByPositionDifference(makePoint(0.0, -1.0, 0.0), origin)), -M_PI / 2.0, 1e-9);

  // Identical points: atan2(0,0) -> yaw 0 (identity quaternion).
  const auto identity = getQuaternionByPositionDifference(origin, origin);
  EXPECT_NEAR(yawOf(identity), 0.0, 1e-9);
  EXPECT_DOUBLE_EQ(identity.w, 1.0);
}
