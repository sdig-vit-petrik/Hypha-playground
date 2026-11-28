/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, 2013, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Willow Garage, Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * Author: Eitan Marder-Eppstein
 *********************************************************************/
#ifndef COSTMAP_2D_OBSERVATION_H_
#define COSTMAP_2D_OBSERVATION_H_

#include <geometry_msgs/Point.h>
#include <geometry_msgs/Point32.h>
#include <hypha_base/time.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>

#include <vector>

namespace costmap_2d
{

/**
 * @brief Stores an observation in terms of a point cloud and the origin of the source
 * @note Tried to make members and constructor arguments const but the compiler would not accept the default
 * assignment operator for vector insertion!
 *
 * Upstream's cloud is a sensor_msgs::PointCloud2 and carries its stamp. Here it is a vector of
 * points, in the global frame of the costmap, and the stamp is a member: the laser scan is the one
 * source, and the points are all the layer reads.
 */
class Observation
{
public:
  /**
   * @brief  Creates an empty observation
   */
  Observation() : obstacle_range_(0.0), raytrace_range_(0.0)
  {
  }

  /**
   * @brief  Creates an observation from an origin point and a point cloud
   * @param origin The origin point of the observation
   * @param cloud The point cloud of the observation, in the global frame
   * @param obstacle_range The range out to which an observation should be able to insert obstacles
   * @param raytrace_range The range out to which an observation should be able to clear via raytracing
   * @param stamp The time the observation was made
   */
  Observation(const geometry_msgs::Point& origin, std::vector<geometry_msgs::Point32> cloud, double obstacle_range,
              double raytrace_range, hypha::Time stamp) :
      origin_(origin), cloud_(std::move(cloud)), obstacle_range_(obstacle_range), raytrace_range_(raytrace_range),
      stamp_(stamp)
  {
  }

  /**
   * @brief  Upstream's constructor: an origin point and a PointCloud2 (its x, y and z are taken)
   */
  Observation(const geometry_msgs::Point& origin, const sensor_msgs::PointCloud2& cloud, double obstacle_range,
              double raytrace_range) :
      origin_(origin), obstacle_range_(obstacle_range), raytrace_range_(raytrace_range)
  {
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(cloud, "x"), iter_y(cloud, "y"), iter_z(cloud, "z");
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
    {
      geometry_msgs::Point32 point;
      point.x = *iter_x;
      point.y = *iter_y;
      point.z = *iter_z;
      cloud_.push_back(point);
    }
  }

  /**
   * @brief  Creates an observation from a point cloud
   * @param cloud The point cloud of the observation, in the global frame
   * @param obstacle_range The range out to which an observation should be able to insert obstacles
   */
  Observation(std::vector<geometry_msgs::Point32> cloud, double obstacle_range) :
      cloud_(std::move(cloud)), obstacle_range_(obstacle_range), raytrace_range_(0.0)
  {
  }

  geometry_msgs::Point origin_;
  std::vector<geometry_msgs::Point32> cloud_;
  double obstacle_range_, raytrace_range_;
  hypha::Time stamp_;
};

}  // namespace costmap_2d

#endif  // COSTMAP_2D_OBSERVATION_H_
