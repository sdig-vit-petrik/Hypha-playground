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
 *         David V. Lu!!
 *********************************************************************/
#include <costmap_2d/obstacle_layer.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <costmap_2d/costmap_math.h>

#include <hypha/message_stamp.h>
#include <hypha_log/hypha_log.h>

#include <cmath>

HYPHA_LOG_MODULE_INIT("costmap_2d")

using costmap_2d::NO_INFORMATION;
using costmap_2d::LETHAL_OBSTACLE;
using costmap_2d::FREE_SPACE;

using costmap_2d::ObservationBuffer;
using costmap_2d::Observation;

namespace costmap_2d
{

void ObstacleLayer::onInitialize()
{
  rolling_window_ = layered_costmap_->isRolling();

  const bool track_unknown_space = params_.optional<bool>("track_unknown_space", layered_costmap_->isTrackingUnknown());
  if (track_unknown_space)
    default_value_ = NO_INFORMATION;
  else
    default_value_ = FREE_SPACE;

  ObstacleLayer::matchSize();
  current_ = true;

  global_frame_ = layered_costmap_->getGlobalFrameID();

  // the parameters of cfg/ObstaclePlugin.cfg, with its defaults
  enabled_ = params_.optional<bool>("enabled", true);
  footprint_clearing_enabled_ = params_.optional<bool>("footprint_clearing_enabled", true);
  max_obstacle_height_ = params_.optional<double>("max_obstacle_height", 2.0, hypha::constraints::range(0.0, 50.0));
  combination_method_ = static_cast<int>(params_.optional<int64_t>("combination_method", 1, hypha::constraints::range(0, 2)));

  const std::vector<std::string> sources = params_.optionalArray<std::string>("observation_sources").value_or(std::vector<std::string>{});
  for (const std::string& source : sources)
  {
    const hypha::ConfigView source_params(params_.name(source));

    double observation_keep_time, expected_update_rate, min_obstacle_height, max_obstacle_height;
    std::string topic, sensor_frame, data_type;
    bool inf_is_valid, clearing, marking;

    topic = source_params.optional<std::string>("topic", source);
    sensor_frame = source_params.optional<std::string>("sensor_frame", std::string(""));
    observation_keep_time = source_params.optional<double>("observation_persistence", 0.0, hypha::constraints::range(0.0, 3600.0));
    expected_update_rate = source_params.optional<double>("expected_update_rate", 0.0, hypha::constraints::range(0.0, 3600.0));
    data_type = source_params.optional<std::string>("data_type", std::string("LaserScan"));
    min_obstacle_height = source_params.optional<double>("min_obstacle_height", 0.0, hypha::constraints::finite());
    max_obstacle_height = source_params.optional<double>("max_obstacle_height", 2.0, hypha::constraints::finite());
    inf_is_valid = source_params.optional<bool>("inf_is_valid", false);
    clearing = source_params.optional<bool>("clearing", false);
    marking = source_params.optional<bool>("marking", true);

    if (data_type != "LaserScan" && data_type != "PointCloud2")
    {
      HYPHA_LOG_FATAL("The observation source {} is of the data type {}: LaserScan and PointCloud2 are taken", source, data_type);
      throw hypha::ConfigError("costmap_2d: observation source '" + source + "' is of the data type '" + data_type +
                               "'; the types are LaserScan and PointCloud2 (PointCloud is not in the SDK)");
    }
    source_types_[source] = data_type;

    const double obstacle_range = source_params.optional<double>("obstacle_range", 2.5, hypha::constraints::positive());
    const double raytrace_range = source_params.optional<double>("raytrace_range", 3.0, hypha::constraints::positive());

    HYPHA_LOG_DEBUG("Creating an observation buffer for source {}, topic {}, frame {}", source, topic, sensor_frame);

    observation_buffers_.push_back(
        std::shared_ptr < ObservationBuffer
            > (new ObservationBuffer(topic, observation_keep_time, expected_update_rate, min_obstacle_height,
                                     max_obstacle_height, obstacle_range, raytrace_range, sensor_frame)));
    sources_[source] = Source{observation_buffers_.back(), inf_is_valid};

    if (marking)
      marking_buffers_.push_back(observation_buffers_.back());

    if (clearing)
      clearing_buffers_.push_back(observation_buffers_.back());

    HYPHA_LOG_DEBUG("Created an observation buffer for source {}, topic {}, global frame: {}, " "expected update rate: {:.2f}, observation persistence: {:.2f}", source, topic, global_frame_, expected_update_rate, observation_keep_time);
  }
}

ObstacleLayer::~ObstacleLayer()
{
}

ObstacleLayer::ScanResult ObstacleLayer::addLaserScan(const std::string& source, const sensor_msgs::LaserScan& raw_message,
                                                      const TransformLookup& lookup)
{
  const auto found = sources_.find(source);
  if (found == sources_.end())
  {
    return ScanResult::Done;
  }
  const std::optional<hypha::Time> stamp = hypha::fromRosTime(raw_message.header.stamp);
  if (!stamp.has_value())
  {
    HYPHA_LOG_WARN("A laser scan with a stamp that is no time is ignored");
    return ScanResult::Done;
  }

  // the laserScanValidInfCallback of upstream: an infinite range is a reading of the maximum
  float epsilon = 0.0001;  // a tenth of a millimeter
  sensor_msgs::LaserScan message = raw_message;
  if (found->second.inf_is_valid)
  {
    for (size_t i = 0; i < message.ranges.size(); i++)
    {
      float range = message.ranges[ i ];
      if (!std::isfinite(range) && range > 0)
      {
        message.ranges[ i ] = message.range_max - epsilon;
      }
    }
  }

  // check whether the origin frame has been set explicitly or whether we should get it from the scan
  const std::string origin_frame = found->second.buffer->sensorFrame() == "" ? message.header.frame_id : found->second.buffer->sensorFrame();
  const std::optional<move_base::Transform> global_from_sensor = lookup(message.header.frame_id, *stamp);
  const std::optional<move_base::Transform> global_from_origin = lookup(origin_frame, *stamp);
  if (!global_from_sensor.has_value() || !global_from_origin.has_value())
  {
    return ScanResult::WaitForTf;
  }

  // laser_geometry's projectLaser: the beams of a range from range_min up to range_max, at their angle
  if (message.angle_increment == 0.0F && message.ranges.size() > 1)
  {
    HYPHA_LOG_WARN("The laser scan has no angle increment, it seems malformed. Ignore this laser scan.");
    return ScanResult::Done;
  }
  std::vector<geometry_msgs::Point32> cloud;
  cloud.reserve(message.ranges.size());
  for (size_t i = 0; i < message.ranges.size(); ++i)
  {
    const float range = message.ranges[i];
    if (range < message.range_max && range >= message.range_min)
    {
      const float angle = message.angle_min + static_cast<float>(i) * message.angle_increment;
      geometry_msgs::Point32 point;
      point.x = range * std::cos(angle);
      point.y = range * std::sin(angle);
      point.z = 0.0F;
      cloud.push_back(point);
    }
  }

  found->second.buffer->bufferCloud(cloud, *global_from_sensor, *global_from_origin, *stamp, layered_costmap_->getTime());
  return ScanResult::Done;
}

ObstacleLayer::ScanResult ObstacleLayer::addPointCloud2(const std::string& source, const sensor_msgs::PointCloud2& message,
                                                        const TransformLookup& lookup)
{
  const auto found = sources_.find(source);
  if (found == sources_.end())
  {
    return ScanResult::Done;
  }
  const std::optional<hypha::Time> stamp = hypha::fromRosTime(message.header.stamp);
  if (!stamp.has_value())
  {
    HYPHA_LOG_WARN("A point cloud with a stamp that is no time is ignored");
    return ScanResult::Done;
  }

  // check whether the origin frame has been set explicitly or whether we should get it from the cloud
  const std::string origin_frame = found->second.buffer->sensorFrame() == "" ? message.header.frame_id : found->second.buffer->sensorFrame();
  const std::optional<move_base::Transform> global_from_sensor = lookup(message.header.frame_id, *stamp);
  const std::optional<move_base::Transform> global_from_origin = lookup(origin_frame, *stamp);
  if (!global_from_sensor.has_value() || !global_from_origin.has_value())
  {
    return ScanResult::WaitForTf;
  }

  bool has_x = false, has_y = false, has_z = false;
  for (const sensor_msgs::PointField& field : message.fields)
  {
    const bool float32 = field.datatype == sensor_msgs::PointField::FLOAT32;
    has_x = has_x || (field.name == "x" && float32);
    has_y = has_y || (field.name == "y" && float32);
    has_z = has_z || (field.name == "z" && float32);
  }
  if (!has_x || !has_y || !has_z)
  {
    HYPHA_LOG_WARN_THROTTLE(5.0, "The point cloud of {} has no float32 x, y and z: ignored", source);
    return ScanResult::Done;
  }

  std::vector<geometry_msgs::Point32> cloud;
  cloud.reserve(static_cast<size_t>(message.width) * message.height);
  sensor_msgs::PointCloud2ConstIterator<float> iter_x(message, "x"), iter_y(message, "y"), iter_z(message, "z");
  for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
  {
    if (!std::isfinite(*iter_x) || !std::isfinite(*iter_y) || !std::isfinite(*iter_z))
      continue;
    geometry_msgs::Point32 point;
    point.x = *iter_x;
    point.y = *iter_y;
    point.z = *iter_z;
    cloud.push_back(point);
  }

  found->second.buffer->bufferCloud(cloud, *global_from_sensor, *global_from_origin, *stamp, layered_costmap_->getTime());
  return ScanResult::Done;
}

void ObstacleLayer::updateBounds(double robot_x, double robot_y, double robot_yaw, double* min_x,
                                          double* min_y, double* max_x, double* max_y)
{
  if (rolling_window_)
    updateOrigin(robot_x - getSizeInMetersX() / 2, robot_y - getSizeInMetersY() / 2);
  useExtraBounds(min_x, min_y, max_x, max_y);

  bool current = true;
  std::vector<Observation> observations, clearing_observations;

  // get the marking observations
  current = current && getMarkingObservations(observations);

  // get the clearing observations
  current = current && getClearingObservations(clearing_observations);

  // update the global current status
  current_ = current;

  // raytrace freespace
  for (unsigned int i = 0; i < clearing_observations.size(); ++i)
  {
    raytraceFreespace(clearing_observations[i], min_x, min_y, max_x, max_y);
  }

  // place the new obstacles into a priority queue... each with a priority of zero to begin with
  for (std::vector<Observation>::const_iterator it = observations.begin(); it != observations.end(); ++it)
  {
    const Observation& obs = *it;

    double sq_obstacle_range = obs.obstacle_range_ * obs.obstacle_range_;

    for (const geometry_msgs::Point32& point : obs.cloud_)
    {
      double px = point.x, py = point.y, pz = point.z;

      // if the obstacle is too high or too far away from the robot we won't add it
      if (pz > max_obstacle_height_)
      {
        HYPHA_LOG_DEBUG("The point is too high");
        continue;
      }

      // compute the squared distance from the hitpoint to the pointcloud's origin
      double sq_dist = (px - obs.origin_.x) * (px - obs.origin_.x) + (py - obs.origin_.y) * (py - obs.origin_.y)
          + (pz - obs.origin_.z) * (pz - obs.origin_.z);

      // if the point is far enough away... we won't consider it
      if (sq_dist >= sq_obstacle_range)
      {
        HYPHA_LOG_DEBUG("The point is too far away");
        continue;
      }

      // now we need to compute the map coordinates for the observation
      unsigned int mx, my;
      if (!worldToMap(px, py, mx, my))
      {
        HYPHA_LOG_DEBUG("Computing map coords failed");
        continue;
      }

      unsigned int index = getIndex(mx, my);
      costmap_[index] = LETHAL_OBSTACLE;
      touch(px, py, min_x, min_y, max_x, max_y);
    }
  }

  updateFootprint(robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y);
}

void ObstacleLayer::updateFootprint(double robot_x, double robot_y, double robot_yaw, double* min_x, double* min_y,
                                    double* max_x, double* max_y)
{
    if (!footprint_clearing_enabled_) return;
    transformFootprint(robot_x, robot_y, robot_yaw, getFootprint(), transformed_footprint_);

    for (unsigned int i = 0; i < transformed_footprint_.size(); i++)
    {
      touch(transformed_footprint_[i].x, transformed_footprint_[i].y, min_x, min_y, max_x, max_y);
    }
}

void ObstacleLayer::updateCosts(costmap_2d::Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j)
{
  if (footprint_clearing_enabled_)
  {
    setConvexPolygonCost(transformed_footprint_, costmap_2d::FREE_SPACE);
  }

  switch (combination_method_)
  {
    case 0:  // Overwrite
      updateWithOverwrite(master_grid, min_i, min_j, max_i, max_j);
      break;
    case 1:  // Maximum
      updateWithMax(master_grid, min_i, min_j, max_i, max_j);
      break;
    default:  // Nothing
      break;
  }
}

void ObstacleLayer::addStaticObservation(costmap_2d::Observation& obs, bool marking, bool clearing)
{
  if (marking)
    static_marking_observations_.push_back(obs);
  if (clearing)
    static_clearing_observations_.push_back(obs);
}

void ObstacleLayer::clearStaticObservations(bool marking, bool clearing)
{
  if (marking)
    static_marking_observations_.clear();
  if (clearing)
    static_clearing_observations_.clear();
}

bool ObstacleLayer::getMarkingObservations(std::vector<Observation>& marking_observations) const
{
  bool current = true;
  // get the marking observations
  for (unsigned int i = 0; i < marking_buffers_.size(); ++i)
  {
    marking_buffers_[i]->getObservations(marking_observations, layered_costmap_->getTime());
    current = marking_buffers_[i]->isCurrent(layered_costmap_->getTime()) && current;
  }
  marking_observations.insert(marking_observations.end(),
                              static_marking_observations_.begin(), static_marking_observations_.end());
  return current;
}

bool ObstacleLayer::getClearingObservations(std::vector<Observation>& clearing_observations) const
{
  bool current = true;
  // get the clearing observations
  for (unsigned int i = 0; i < clearing_buffers_.size(); ++i)
  {
    clearing_buffers_[i]->getObservations(clearing_observations, layered_costmap_->getTime());
    current = clearing_buffers_[i]->isCurrent(layered_costmap_->getTime()) && current;
  }
  clearing_observations.insert(clearing_observations.end(),
                              static_clearing_observations_.begin(), static_clearing_observations_.end());
  return current;
}

void ObstacleLayer::raytraceFreespace(const Observation& clearing_observation, double* min_x, double* min_y,
                                              double* max_x, double* max_y)
{
  double ox = clearing_observation.origin_.x;
  double oy = clearing_observation.origin_.y;

  // get the map coordinates of the origin of the sensor
  unsigned int x0, y0;
  if (!worldToMap(ox, oy, x0, y0))
  {
    HYPHA_LOG_WARN_THROTTLE(1.0, "The origin for the sensor at ({:.2f}, {:.2f}) is out of map bounds. So, the costmap cannot raytrace for it.", ox, oy);
    return;
  }

  // we can pre-compute the enpoints of the map outside of the inner loop... we'll need these later
  double origin_x = origin_x_, origin_y = origin_y_;
  double map_end_x = origin_x + size_x_ * resolution_;
  double map_end_y = origin_y + size_y_ * resolution_;


  touch(ox, oy, min_x, min_y, max_x, max_y);

  // for each point in the cloud, we want to trace a line from the origin and clear obstacles along it
  for (const geometry_msgs::Point32& point : clearing_observation.cloud_)
  {
    double wx = point.x;
    double wy = point.y;

    // now we also need to make sure that the enpoint we're raytracing
    // to isn't off the costmap and scale if necessary
    double a = wx - ox;
    double b = wy - oy;

    // the minimum value to raytrace from is the origin
    if (wx < origin_x)
    {
      double t = (origin_x - ox) / a;
      wx = origin_x;
      wy = oy + b * t;
    }
    if (wy < origin_y)
    {
      double t = (origin_y - oy) / b;
      wx = ox + a * t;
      wy = origin_y;
    }

    // the maximum value to raytrace to is the end of the map
    if (wx > map_end_x)
    {
      double t = (map_end_x - ox) / a;
      wx = map_end_x - .001;
      wy = oy + b * t;
    }
    if (wy > map_end_y)
    {
      double t = (map_end_y - oy) / b;
      wx = ox + a * t;
      wy = map_end_y - .001;
    }

    // now that the vector is scaled correctly... we'll get the map coordinates of its endpoint
    unsigned int x1, y1;

    // check for legality just in case
    if (!worldToMap(wx, wy, x1, y1))
      continue;

    unsigned int cell_raytrace_range = cellDistance(clearing_observation.raytrace_range_);
    MarkCell marker(costmap_, FREE_SPACE);
    // and finally... we can execute our trace to clear obstacles along that line
    raytraceLine(marker, x0, y0, x1, y1, cell_raytrace_range);

    updateRaytraceBounds(ox, oy, wx, wy, clearing_observation.raytrace_range_, min_x, min_y, max_x, max_y);
  }
}

void ObstacleLayer::activate()
{
  for (unsigned int i = 0; i < observation_buffers_.size(); ++i)
  {
    if (observation_buffers_[i])
      observation_buffers_[i]->resetLastUpdated(layered_costmap_->getTime());
  }
}
void ObstacleLayer::deactivate()
{
}

void ObstacleLayer::updateRaytraceBounds(double ox, double oy, double wx, double wy, double range,
                                         double* min_x, double* min_y, double* max_x, double* max_y)
{
  double dx = wx-ox, dy = wy-oy;
  double full_distance = hypot(dx, dy);
  double scale = std::min(1.0, range / full_distance);
  double ex = ox + dx * scale, ey = oy + dy * scale;
  touch(ex, ey, min_x, min_y, max_x, max_y);
}

void ObstacleLayer::reset()
{
    deactivate();
    resetMaps();
    current_ = true;
    activate();
}

}  // namespace costmap_2d
