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
#include <costmap_2d/observation_buffer.h>

#include <hypha_log/hypha_log.h>

#include <algorithm>

using namespace std;

HYPHA_LOG_MODULE_INIT("costmap_2d")

namespace costmap_2d
{
ObservationBuffer::ObservationBuffer(string topic_name, double observation_keep_time, double expected_update_rate,
                                     double min_obstacle_height, double max_obstacle_height, double obstacle_range,
                                     double raytrace_range, string sensor_frame) :
    observation_keep_time_(hypha::Duration::fromSeconds(observation_keep_time)),
    expected_update_rate_(hypha::Duration::fromSeconds(expected_update_rate)),
    sensor_frame_(sensor_frame), topic_name_(topic_name),
    min_obstacle_height_(min_obstacle_height), max_obstacle_height_(max_obstacle_height),
    obstacle_range_(obstacle_range), raytrace_range_(raytrace_range)
{
}

ObservationBuffer::~ObservationBuffer()
{
}

void ObservationBuffer::bufferCloud(const std::vector<geometry_msgs::Point32>& cloud,
                                    const move_base::Transform& global_from_sensor,
                                    const move_base::Transform& global_from_origin, hypha::Time stamp,
                                    hypha::Time now)
{
  // create a new observation on the list to be populated
  observation_list_.push_front(Observation());
  Observation& observation = observation_list_.front();

  // given these observations come from sensors... we'll need to store the origin pt of the sensor
  observation.origin_.x = global_from_origin.origin().x;
  observation.origin_.y = global_from_origin.origin().y;
  observation.origin_.z = global_from_origin.origin().z;

  // make sure to pass on the raytrace/obstacle range of the observation buffer to the observations
  observation.raytrace_range_ = raytrace_range_;
  observation.obstacle_range_ = obstacle_range_;
  observation.stamp_ = stamp;

  // transform the point cloud, and keep the points that are within our height bounds
  observation.cloud_.reserve(cloud.size());
  for (const geometry_msgs::Point32& point : cloud)
  {
    const move_base::Transform at = global_from_sensor * move_base::Transform({point.x, point.y, point.z}, {});
    const float z = static_cast<float>(at.origin().z);
    if (z <= max_obstacle_height_ && z >= min_obstacle_height_)
    {
      geometry_msgs::Point32 global;
      global.x = static_cast<float>(at.origin().x);
      global.y = static_cast<float>(at.origin().y);
      global.z = z;
      observation.cloud_.push_back(global);
    }
  }

  // if the update was successful, we want to update the last updated time
  last_updated_ = now;

  // we'll also remove any stale observations from the list
  purgeStaleObservations(now);
}

// returns a copy of the observations
void ObservationBuffer::getObservations(vector<Observation>& observations, hypha::Time now)
{
  // first... let's make sure that we don't have any stale observations
  purgeStaleObservations(now);

  // now we'll just copy the observations for the caller
  list<Observation>::iterator obs_it;
  for (obs_it = observation_list_.begin(); obs_it != observation_list_.end(); ++obs_it)
  {
    observations.push_back(*obs_it);
  }
}

void ObservationBuffer::purgeStaleObservations(hypha::Time)
{
  if (!observation_list_.empty())
  {
    list<Observation>::iterator obs_it = observation_list_.begin();
    // if we're keeping observations for no time... then we'll only keep one observation
    if (observation_keep_time_ == hypha::Duration::fromSeconds(0.0))
    {
      observation_list_.erase(++obs_it, observation_list_.end());
      return;
    }

    // otherwise... we'll have to loop through the observations to see which ones are stale
    for (obs_it = observation_list_.begin(); obs_it != observation_list_.end(); ++obs_it)
    {
      Observation& obs = *obs_it;
      // check if the observation is out of date... and if it is, remove it and those that follow from the list
      if ((last_updated_ - obs.stamp_) > observation_keep_time_)
      {
        observation_list_.erase(obs_it, observation_list_.end());
        return;
      }
    }
  }
}

bool ObservationBuffer::isCurrent(hypha::Time now) const
{
  if (expected_update_rate_ == hypha::Duration::fromSeconds(0.0))
    return true;

  bool current = (now - last_updated_) <= expected_update_rate_;
  if (!current)
  {
    HYPHA_LOG_WARN("The {} observation buffer has not been updated for {:.2f} seconds, and it should be updated every {:.2f} seconds.", topic_name_, (now - last_updated_).nanos() * 1e-9, expected_update_rate_.nanos() * 1e-9);
  }
  return current;
}

void ObservationBuffer::resetLastUpdated(hypha::Time now)
{
  last_updated_ = now;
}
}  // namespace costmap_2d
