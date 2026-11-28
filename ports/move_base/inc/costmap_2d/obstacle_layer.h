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
#ifndef COSTMAP_2D_OBSTACLE_LAYER_H_
#define COSTMAP_2D_OBSTACLE_LAYER_H_

#include <costmap_2d/costmap_layer.h>
#include <costmap_2d/layered_costmap.h>
#include <costmap_2d/observation_buffer.h>
#include <costmap_2d/footprint.h>
#include <nav_msgs/OccupancyGrid.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/PointCloud2.h>

#include <functional>
#include <map>
#include <optional>

#include "move_base/transform.h"

namespace costmap_2d
{

/**
 * @class ObstacleLayer
 * @brief Takes laser scans of its sources and marks and clears the costmap with them
 *
 * Upstream subscribed to the topics of its sources, held each message in a tf2 message filter and
 * projected it with laser_geometry. Here the node that owns the costmap gives the layer each scan
 * (addLaserScan) and the transforms it asks for, and the projection is the one of laser_geometry's
 * projectLaser: the beams with a range in [range_min, range_max), at their angle. The sources of the
 * parameter table are of the data type LaserScan or PointCloud2 (the old PointCloud message is
 * not in the SDK).
 */
class ObstacleLayer : public CostmapLayer
{
public:
  ObstacleLayer()
  {
    costmap_ = NULL;  // this is the unsigned char* member of parent class Costmap2D.
  }

  virtual ~ObstacleLayer();
  virtual void onInitialize();
  virtual void updateBounds(double robot_x, double robot_y, double robot_yaw, double* min_x, double* min_y,
                            double* max_x, double* max_y);
  virtual void updateCosts(costmap_2d::Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j);

  virtual void activate();
  virtual void deactivate();
  virtual void reset();

  /// The transform of @p frame in the global frame of the costmap at @p stamp, or none when TF
  /// has none yet.
  using TransformLookup = std::function<std::optional<move_base::Transform>(const std::string& frame, hypha::Time stamp)>;

  enum class ScanResult
  {
    Done,       ///< the scan is in the buffers of the source, or was refused for good
    WaitForTf,  ///< the transform of its stamp is not there yet: give it again later
  };

  /**
   * @brief Whether a source of this name is in the parameter table of the layer.
   */
  bool hasSource(const std::string& source) const
  {
    return sources_.count(source) != 0;
  }

  /**
   * @brief Buffers a laser scan of @p source: the laserScanCallback (and laserScanValidInfCallback)
   * of upstream, with the transforms given by @p lookup.
   */
  ScanResult addLaserScan(const std::string& source, const sensor_msgs::LaserScan& scan,
                          const TransformLookup& lookup);

  // for testing purposes
  /**
   * @brief Buffers a point cloud of @p source: pointCloud2Callback of upstream. The cloud needs the
   * float32 fields x, y and z.
   */
  ScanResult addPointCloud2(const std::string& source, const sensor_msgs::PointCloud2& cloud,
                            const TransformLookup& lookup);

  /// The observation sources of the table: each name with its data type (LaserScan or PointCloud2).
  const std::map<std::string, std::string>& sourceTypes() const
  {
    return source_types_;
  }

  void addStaticObservation(costmap_2d::Observation& obs, bool marking, bool clearing);
  void clearStaticObservations(bool marking, bool clearing);

protected:
  bool getMarkingObservations(std::vector<costmap_2d::Observation>& marking_observations) const;
  bool getClearingObservations(std::vector<costmap_2d::Observation>& clearing_observations) const;
  virtual void raytraceFreespace(const costmap_2d::Observation& clearing_observation, double* min_x, double* min_y,
                                 double* max_x, double* max_y);
  void updateRaytraceBounds(double ox, double oy, double wx, double wy, double range, double* min_x, double* min_y,
                            double* max_x, double* max_y);

  std::vector<geometry_msgs::Point> transformed_footprint_;
  bool footprint_clearing_enabled_;
  void updateFootprint(double robot_x, double robot_y, double robot_yaw, double* min_x, double* min_y,
                       double* max_x, double* max_y);

  std::string global_frame_;  ///< @brief The global frame for the costmap
  double max_obstacle_height_;  ///< @brief Max Obstacle Height

  struct Source
  {
    std::shared_ptr<costmap_2d::ObservationBuffer> buffer;
    bool inf_is_valid;
  };
  std::map<std::string, std::string> source_types_;  ///< @brief The data types of the sources, by name
  std::map<std::string, Source> sources_;  ///< @brief The sources of the table, by name
  std::vector<std::shared_ptr<costmap_2d::ObservationBuffer> > observation_buffers_;  ///< @brief Used to store observations from various sensors
  std::vector<std::shared_ptr<costmap_2d::ObservationBuffer> > marking_buffers_;  ///< @brief Used to store observation buffers used for marking obstacles
  std::vector<std::shared_ptr<costmap_2d::ObservationBuffer> > clearing_buffers_;  ///< @brief Used to store observation buffers used for clearing obstacles

  // Used only for testing purposes
  std::vector<costmap_2d::Observation> static_clearing_observations_, static_marking_observations_;

  bool rolling_window_;
  int combination_method_;
};

}  // namespace costmap_2d

#endif  // COSTMAP_2D_OBSTACLE_LAYER_H_
