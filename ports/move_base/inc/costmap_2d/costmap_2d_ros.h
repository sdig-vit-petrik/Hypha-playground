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
#ifndef COSTMAP_2D_COSTMAP_2D_ROS_H_
#define COSTMAP_2D_COSTMAP_2D_ROS_H_

#include <costmap_2d/layered_costmap.h>
#include <costmap_2d/layer.h>
#include <costmap_2d/costmap_2d.h>
#include <costmap_2d/footprint.h>
#include <costmap_2d/inflation_layer.h>
#include <costmap_2d/obstacle_layer.h>
#include <costmap_2d/static_layer.h>
#include <costmap_2d/voxel_layer.h>
#include <costmap_2d/costmap_2d_publisher.h>

#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Polygon.h>
#include <geometry_msgs/PolygonStamped.h>
#include <nav_msgs/OccupancyGrid.h>
#include <hypha/hypha.h>

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "move_base/transform.h"

namespace costmap_2d
{
/** @brief A 2D costmap provides cost data for path planning, with its layers, its footprint and
 * the pose of the robot in it.
 *
 * Upstream's class is `Costmap2DROS`: a thread that updates the layered costmap at
 * `update_frequency`, a publisher of the grid, the layers loaded by pluginlib, and tf2 for the
 * pose of the robot. Here the owner of the costmap (a cycle) calls updateIfDue() in its step; the
 * layers are the three of this port (`static`, `obstacle`, `voxel`, `inflation`) named in the table's
 * `plugins`; and TF is a lookup the owner gives (setTransformLookup), which works in a step.
 *
 * The parameters are those of cfg/Costmap2D.cfg and of the table: global_frame, robot_base_frame,
 * transform_tolerance, update_frequency, publish_frequency, rolling_window, track_unknown_space,
 * width, height, resolution, origin_x, origin_y, footprint_padding, footprint or robot_radius, and
 * `plugins`, a list of names, each with a table of its own that has a `type`.
 */
class Costmap2DRos
{
public:
  /// A transform and the time TF has it at: the time 0 is a transform that holds at every time (a
  /// static one), which no tolerance applies to.
  struct TimedTransform
  {
    TimedTransform(const move_base::Transform& t, hypha::Time s = {}) : transform(t), stamp(s)
    {
    }
    move_base::Transform transform;
    hypha::Time stamp;
  };

  /// The transform of @p source in @p target at @p stamp (the latest, for the time 0), or none.
  using TransformLookup = std::function<std::optional<TimedTransform>(
      const std::string& target, const std::string& source, hypha::Time stamp)>;

  /**
   * @brief  Constructor for the wrapper
   * @param name The name of the costmap: the name of its table in the parameter file
   * @throws hypha::ConfigError for a value out of range, a layer of a type that is not ported, or a
   *         footprint that is none
   */
  explicit Costmap2DRos(const std::string& name);
  ~Costmap2DRos();

  Costmap2DRos(const Costmap2DRos&) = delete;
  Costmap2DRos& operator=(const Costmap2DRos&) = delete;

  /// How the owner gives TF: before the first update.
  void setTransformLookup(TransformLookup lookup)
  {
    lookup_ = std::move(lookup);
  }

  /// The transform of @p source in @p target as the owner's lookup has it, or none (its age is not judged).
  std::optional<move_base::Transform> lookupTransform(const std::string& target, const std::string& source,
                                                      hypha::Time stamp = {}) const
  {
    if (!lookup_) {
      return std::nullopt;
    }
    const std::optional<TimedTransform> found = lookup_(target, source, stamp);
    return found.has_value() ? std::optional<move_base::Transform>(found->transform) : std::nullopt;
  }

  /**
   * @brief Update the costmap if its period has passed, as upstream's map update thread did: the
   * layers' bounds and costs around the pose of the robot.
   * @return true when it updated
   */
  bool updateIfDue(hypha::Time now);

  /** @brief Update the costmap now (upstream: updateMap()). */
  void updateMap(hypha::Time now);

  /**
   * @brief Stops costmap updates and unsubscribes from the sensor topics.
   */
  void stop();

  /**
   * @brief Subscribes to sensor topics if necessary and starts costmap updates.
   */
  void start();

  /**
   * @brief Stops the costmap from updating, but sensor data still comes in over the wire
   */
  void pause();

  /**
   * @brief Resumes costmap updates
   */
  void resume();

  void resetLayers();

  /** @brief Same as getLayeredCostmap()->isCurrent(). */
  bool isCurrent()
  {
    return layered_costmap_->isCurrent();
  }

  /**
   * @brief Is the costmap stopped
   */
  bool isStopped() const
  {
    return stopped_;
  }

  /**
   * @brief Get the pose of the robot in the global frame of the costmap
   * @param global_pose Will be set to the pose of the robot in the global frame of the costmap
   * @return True if the pose was set successfully, false otherwise
   */
  bool getRobotPose(geometry_msgs::PoseStamped& global_pose, hypha::Time now) const;

  /** @brief Return a pointer to the "master" costmap which receives updates from all the layers.
   *
   * Same as calling getLayeredCostmap()->getCostmap(). */
  Costmap2D* getCostmap()
  {
    return layered_costmap_->getCostmap();
  }

  /**
   * @brief  Return the global frame of the costmap
   * @return The global frame of the costmap
   */
  std::string getGlobalFrameID() const
  {
    return global_frame_;
  }

  /**
   * @brief  Return the frame of the robot base
   * @return The frame of the robot base
   */
  std::string getBaseFrameID() const
  {
    return robot_base_frame_;
  }
  LayeredCostmap* getLayeredCostmap()
  {
    return layered_costmap_.get();
  }

  /** @brief Returns the current padded footprint as a geometry_msgs::Polygon. */
  geometry_msgs::Polygon getRobotFootprintPolygon() const
  {
    return toPolygon(padded_footprint_);
  }

  /** @brief Return the current footprint of the robot as a vector of points.
   *
   * This version of the footprint is padded by the footprint_padding_
   * distance, set in the rosparam "footprint_padding".
   *
   * The footprint initially comes from the rosparam "footprint" but
   * can be overwritten by dynamic reconfigure or by messages received
   * on the "footprint" topic. */
  std::vector<geometry_msgs::Point> getRobotFootprint() const
  {
    return padded_footprint_;
  }

  /** @brief Return the current unpadded footprint of the robot as a vector of points.
   *
   * This is the raw version of the footprint without padding. */
  std::vector<geometry_msgs::Point> getUnpaddedRobotFootprint() const
  {
    return unpadded_footprint_;
  }

  /** @brief Build the oriented footprint of the robot at the robot's current location. */
  void getOrientedFootprint(std::vector<geometry_msgs::Point>& oriented_footprint, hypha::Time now) const;

  /** @brief Set the footprint of the robot to be the given set of
   * points, padded by footprint_padding.
   *
   * Should be a convex polygon, though this is not enforced. */
  void setUnpaddedRobotFootprint(const std::vector<geometry_msgs::Point>& points);

  /** @brief Set the footprint of the robot to be the given polygon, padded by footprint_padding. */
  void setUnpaddedRobotFootprintPolygon(const geometry_msgs::Polygon& footprint);

  /// The layers of the type, or none: the owner gives them their input.
  StaticLayer* staticLayer() const
  {
    return static_layer_;
  }
  /// The obstacle layer, or the voxel layer (which is one)
  ObstacleLayer* obstacleLayer() const
  {
    return obstacle_layer_;
  }
  VoxelLayer* voxelLayer() const
  {
    return voxel_layer_;
  }

  /// Whether the pose of the robot has been found and the costmap updated at least once.
  bool initialized() const
  {
    return initialized_;
  }

  /// What upstream's map update loop published when `publish_frequency` was due: the grid (the
  /// whole of it, or the window that changed since the last), none when it is not due.
  std::optional<Costmap2DPublisher::Publication> publishDue(hypha::Time now);

  /// The footprint at the pose of the last update, for the topic `published_footprint`: set by
  /// every update, and given once.
  std::optional<geometry_msgs::PolygonStamped> takePublishedFootprint()
  {
    auto footprint = std::move(published_footprint_);
    published_footprint_.reset();
    return footprint;
  }

  const std::string& name() const
  {
    return name_;
  }

private:
  std::unique_ptr<LayeredCostmap> layered_costmap_;
  std::string name_;
  std::string global_frame_;  ///< The global frame for the costmap
  std::string robot_base_frame_;  ///< The frame_id of the robot base
  double transform_tolerance_;  ///< timeout before transform errors

  bool stop_updates_, initialized_, stopped_;
  double footprint_padding_;
  double update_period_, publish_period_;
  hypha::Time last_update_, last_publish_;
  bool updated_once_{false};

  std::vector<geometry_msgs::Point> unpadded_footprint_;
  std::vector<geometry_msgs::Point> padded_footprint_;

  std::unique_ptr<Costmap2DPublisher> publisher_;
  std::optional<geometry_msgs::PolygonStamped> published_footprint_;

  StaticLayer* static_layer_{nullptr};
  ObstacleLayer* obstacle_layer_{nullptr};
  VoxelLayer* voxel_layer_{nullptr};
  TransformLookup lookup_;
};
// class Costmap2DRos
}  // namespace costmap_2d

#endif  // COSTMAP_2D_COSTMAP_2D_ROS_H_
