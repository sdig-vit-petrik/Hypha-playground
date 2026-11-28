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
#ifndef COSTMAP_2D_OBSERVATION_BUFFER_H_
#define COSTMAP_2D_OBSERVATION_BUFFER_H_

#include <vector>
#include <list>
#include <string>
#include <costmap_2d/observation.h>
#include <hypha_base/time.h>

#include <functional>
#include <optional>

#include "move_base/transform.h"

namespace costmap_2d
{
/**
 * @class ObservationBuffer
 * @brief Takes in the points of sensors, transforms them to the desired frame, and stores them
 *
 * Upstream took a sensor_msgs::PointCloud2 and a tf2 buffer. Here the caller gives the points in
 * the frame of the sensor and the transform of the sensor in the global frame at their time: the
 * node looks that up where it has TF, and the buffer needs neither a clock nor tf2.
 */
class ObservationBuffer
{
public:
  /**
   * @brief  Constructs an observation buffer
   * @param  topic_name The topic of the observations, used as the name of the buffer
   * @param  observation_keep_time How long to keep a point cloud around, in seconds
   * @param  expected_update_rate How often this buffer is expected to be updated, in seconds
   * @param  min_obstacle_height The minimum height of a hitpoint to be considered legal
   * @param  max_obstacle_height The maximum height of a hitpoint to be considered legal
   * @param  obstacle_range The range to which the sensor should be trusted for inserting obstacles
   * @param  raytrace_range The range to which the sensor should be trusted for raytracing to clear out space
   */
  ObservationBuffer(std::string topic_name, double observation_keep_time, double expected_update_rate,
                    double min_obstacle_height, double max_obstacle_height, double obstacle_range,
                    double raytrace_range, std::string sensor_frame = "");

  ~ObservationBuffer();

  /**
   * @brief  Transforms a point cloud and adds it to the buffer
   * @param  cloud The points, in the frame of the sensor
   * @param  global_from_sensor The transform of the sensor frame in the global frame, at @p stamp
   * @param  global_from_origin The transform of the frame of the origin (the sensor_frame of the
   *         buffer when it has one, else that of the cloud) in the global frame, at @p stamp
   * @param  stamp The time of the points
   * @param  now The time now
   */
  void bufferCloud(const std::vector<geometry_msgs::Point32>& cloud, const move_base::Transform& global_from_sensor,
                   const move_base::Transform& global_from_origin, hypha::Time stamp, hypha::Time now);

  /**
   * @brief  Pushes copies of all current observations onto the end of the vector passed in
   * @param  observations The vector to be filled
   */
  void getObservations(std::vector<Observation>& observations, hypha::Time now);

  /**
   * @brief  Check if the observation buffer is being update at its expected rate
   * @return True if it is being updated at the expected rate, false otherwise
   */
  bool isCurrent(hypha::Time now) const;

  /**
   * @brief Lock the observation buffer: nothing locks, the costmaps are one thread's
   */
  /**
   * @brief Reset last updated timestamp
   */
  void resetLastUpdated(hypha::Time now);

  /// The frame the origin of the observations is taken in; empty for the frame of the cloud.
  const std::string& sensorFrame() const
  {
    return sensor_frame_;
  }
  const std::string& topicName() const
  {
    return topic_name_;
  }

private:
  /**
   * @brief  Removes any stale observations from the buffer list
   */
  void purgeStaleObservations(hypha::Time now);

  const hypha::Duration observation_keep_time_;
  const hypha::Duration expected_update_rate_;
  hypha::Time last_updated_;
  std::string sensor_frame_;
  std::list<Observation> observation_list_;
  std::string topic_name_;
  double min_obstacle_height_, max_obstacle_height_;
  double obstacle_range_, raytrace_range_;
};
}  // namespace costmap_2d
#endif  // COSTMAP_2D_OBSERVATION_BUFFER_H_
