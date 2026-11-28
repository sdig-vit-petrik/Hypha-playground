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
#include <costmap_2d/costmap_2d_ros.h>
#include <costmap_2d/layered_costmap.h>
#include <costmap_2d/costmap_2d.h>
#include <hypha/message_stamp.h>
#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <cmath>

HYPHA_LOG_MODULE_INIT("costmap_2d")

using namespace std;

namespace costmap_2d
{

namespace
{
namespace constraints = hypha::constraints;

/// A layer of the type of upstream's plugin class: the names of its pluginlib class, or the short one.
std::shared_ptr<Layer> makeLayer(const std::string& type, const std::string& layer_name)
{
  if (type == "static" || type == "costmap_2d::StaticLayer")
    return std::make_shared<StaticLayer>();
  if (type == "obstacle" || type == "costmap_2d::ObstacleLayer")
    return std::make_shared<ObstacleLayer>();
  if (type == "voxel" || type == "costmap_2d::VoxelLayer")
    return std::make_shared<VoxelLayer>();
  if (type == "inflation" || type == "costmap_2d::InflationLayer")
    return std::make_shared<InflationLayer>();
  throw hypha::ConfigError("costmap_2d: layer '" + layer_name + "' is of the type '" + type +
                           "'; the types are static, obstacle, voxel and inflation");
}
}  // namespace

Costmap2DRos::Costmap2DRos(const std::string& name) :
    name_(name),
    transform_tolerance_(0.3),
    stop_updates_(false),
    initialized_(false),
    stopped_(false),
    footprint_padding_(0.0)
{
  const hypha::ConfigView params(name);

  global_frame_ = params.optional<std::string>("global_frame", std::string("map"));
  robot_base_frame_ = params.optional<std::string>("robot_base_frame", std::string("base_link"));

  const bool rolling_window = params.optional<bool>("rolling_window", false);
  const bool track_unknown_space = params.optional<bool>("track_unknown_space", false);

  layered_costmap_ = std::make_unique<LayeredCostmap>(global_frame_, rolling_window, track_unknown_space);

  const std::vector<std::string> plugins = params.requiredArray<std::string>("plugins");
  for (const std::string& pname : plugins)
  {
    const hypha::ConfigView plugin_params(params.name(pname));
    const std::string type = plugin_params.required<std::string>("type", constraints::nonempty());
    HYPHA_LOG_INFO("{}: Using plugin \"{}\"", name_, pname);

    std::shared_ptr<Layer> plugin = makeLayer(type, pname);
    layered_costmap_->addPlugin(plugin);
    plugin->initialize(layered_costmap_.get(), name + "/" + pname, plugin_params);
    if (auto* layer = dynamic_cast<StaticLayer*>(plugin.get()))
      static_layer_ = layer;
    if (auto* layer = dynamic_cast<ObstacleLayer*>(plugin.get()))
      obstacle_layer_ = layer;
    if (auto* layer = dynamic_cast<VoxelLayer*>(plugin.get()))
      voxel_layer_ = layer;
  }

  // the parameters of cfg/Costmap2D.cfg, with its defaults
  transform_tolerance_ = params.optional<double>("transform_tolerance", 0.3, constraints::range(0.0, 10.0));
  const double map_update_frequency = params.optional<double>("update_frequency", 5.0, constraints::range(0.0, 100.0));
  const double map_publish_frequency = params.optional<double>("publish_frequency", 0.0, constraints::range(0.0, 100.0));
  update_period_ = map_update_frequency > 0.0 ? 1.0 / map_update_frequency : -1.0;
  publish_period_ = map_publish_frequency > 0.0 ? 1.0 / map_publish_frequency : -1.0;

  const double map_width_meters = params.optional<double>("width", 10.0, constraints::range(0.1, 100000.0));
  const double map_height_meters = params.optional<double>("height", 10.0, constraints::range(0.1, 100000.0));
  const double resolution = params.optional<double>("resolution", 0.05, constraints::range(0.001, 50.0));
  const double origin_x = params.optional<double>("origin_x", 0.0, constraints::finite());
  const double origin_y = params.optional<double>("origin_y", 0.0, constraints::finite());
  footprint_padding_ = params.optional<double>("footprint_padding", 0.01, constraints::range(0.0, 10.0));

  setUnpaddedRobotFootprint(makeFootprintFromParams(params));

  if (!layered_costmap_->isSizeLocked())
  {
    layered_costmap_->resizeMap((unsigned int)(map_width_meters / resolution),
                                (unsigned int)(map_height_meters / resolution), resolution, origin_x, origin_y);
  }

  publisher_ = std::make_unique<Costmap2DPublisher>(layered_costmap_->getCostmap(), global_frame_,
                                                    params.optional<bool>("always_send_full_costmap", false));
}

Costmap2DRos::~Costmap2DRos()
{
}

void Costmap2DRos::setUnpaddedRobotFootprintPolygon(const geometry_msgs::Polygon& footprint)
{
  setUnpaddedRobotFootprint(toPointVector(footprint));
}

void Costmap2DRos::setUnpaddedRobotFootprint(const std::vector<geometry_msgs::Point>& points)
{
  unpadded_footprint_ = points;
  padded_footprint_ = points;
  padFootprint(padded_footprint_, footprint_padding_);

  layered_costmap_->setFootprint(padded_footprint_);
}

bool Costmap2DRos::updateIfDue(hypha::Time now)
{
  if (update_period_ <= 0.0)
  {
    return false;
  }
  if (updated_once_ && (now - last_update_).nanos() * 1e-9 < update_period_)
  {
    return false;
  }
  updateMap(now);
  return true;
}

void Costmap2DRos::updateMap(hypha::Time now)
{
  if (!stop_updates_)
  {
    geometry_msgs::PoseStamped pose;
    if (getRobotPose(pose, now))
    {
      double x = pose.pose.position.x,
             y = pose.pose.position.y,
             yaw = move_base::Transform::fromMsg(pose.pose).yaw();

      layered_costmap_->setTime(now);
      layered_costmap_->updateMap(x, y, yaw);

      geometry_msgs::PolygonStamped footprint;
      footprint.header.frame_id = global_frame_;
      footprint.header.stamp = hypha::toRosTime(now);
      transformFootprint(x, y, yaw, padded_footprint_, footprint);
      published_footprint_ = std::move(footprint);

      initialized_ = true;
      updated_once_ = true;
      last_update_ = now;
    }
  }
}

void Costmap2DRos::start()
{
  std::vector < std::shared_ptr<Layer> > *plugins = layered_costmap_->getPlugins();
  // check if we're stopped or just paused
  if (stopped_)
  {
    // if we're stopped we need to re-subscribe to topics
    for (vector<std::shared_ptr<Layer> >::iterator plugin = plugins->begin(); plugin != plugins->end();
        ++plugin)
    {
      (*plugin)->activate();
    }
    stopped_ = false;
  }
  stop_updates_ = false;
}

void Costmap2DRos::stop()
{
  stop_updates_ = true;
  std::vector < std::shared_ptr<Layer> > *plugins = layered_costmap_->getPlugins();
  // unsubscribe from topics
  for (vector<std::shared_ptr<Layer> >::iterator plugin = plugins->begin(); plugin != plugins->end();
      ++plugin)
  {
    (*plugin)->deactivate();
  }
  initialized_ = false;
  stopped_ = true;
}

void Costmap2DRos::pause()
{
  stop_updates_ = true;
  initialized_ = false;
}

void Costmap2DRos::resume()
{
  stop_updates_ = false;
}

void Costmap2DRos::resetLayers()
{
  Costmap2D* top = layered_costmap_->getCostmap();
  top->resetMap(0, 0, top->getSizeInCellsX(), top->getSizeInCellsY());
  std::vector < std::shared_ptr<Layer> > *plugins = layered_costmap_->getPlugins();
  for (vector<std::shared_ptr<Layer> >::iterator plugin = plugins->begin(); plugin != plugins->end();
      ++plugin)
  {
    (*plugin)->reset();
  }
}

bool Costmap2DRos::getRobotPose(geometry_msgs::PoseStamped& global_pose, hypha::Time now) const
{
  global_pose = geometry_msgs::PoseStamped();
  global_pose.pose.orientation.w = 1.0;
  global_pose.header.frame_id = global_frame_;
  if (!lookup_)
  {
    return false;
  }
  // the transform of the robot's base in the global frame, at the latest time TF has it
  const std::optional<TimedTransform> base = lookup_(global_frame_, robot_base_frame_, hypha::Time{});
  if (!base.has_value())
  {
    HYPHA_LOG_ERROR_THROTTLE(1.0, "No Transform available Error looking up robot pose of {} in {}", robot_base_frame_, global_frame_);
    return false;
  }
  // a pose older than the tolerance is no pose: the costmap would be updated round a robot that is not there
  if (base->stamp.nanos() != 0 && (now - base->stamp).nanos() * 1e-9 > transform_tolerance_)
  {
    HYPHA_LOG_WARN_THROTTLE(1.0, "Costmap2DRos transform timeout. Current time: {:.4f}, global_pose stamp: {:.4f}, tolerance: {:.4f}",
                            now.nanos() * 1e-9, base->stamp.nanos() * 1e-9, transform_tolerance_);
    return false;
  }
  const geometry_msgs::Transform t = base->transform.toMsg();
  global_pose.pose.position.x = t.translation.x;
  global_pose.pose.position.y = t.translation.y;
  global_pose.pose.position.z = t.translation.z;
  global_pose.pose.orientation = t.rotation;
  global_pose.header.stamp = hypha::toRosTime(base->stamp);
  return true;
}

void Costmap2DRos::getOrientedFootprint(std::vector<geometry_msgs::Point>& oriented_footprint, hypha::Time now) const
{
  geometry_msgs::PoseStamped global_pose;
  if (!getRobotPose(global_pose, now))
    return;

  double yaw = move_base::Transform::fromMsg(global_pose.pose).yaw();
  transformFootprint(global_pose.pose.position.x, global_pose.pose.position.y, yaw,
                     padded_footprint_, oriented_footprint);
}

std::optional<Costmap2DPublisher::Publication> Costmap2DRos::publishDue(hypha::Time now)
{
  if (publish_period_ <= 0.0 || !layered_costmap_->isInitialized())
  {
    return std::nullopt;
  }
  // the changes of the layers since the last publication
  unsigned int x0, y0, xn, yn;
  layered_costmap_->getBounds(&x0, &xn, &y0, &yn);
  publisher_->updateBounds(x0, xn, y0, yn);

  if (last_publish_.nanos() != 0 && (now - last_publish_).nanos() * 1e-9 < publish_period_)
  {
    return std::nullopt;
  }
  last_publish_ = now;
  return publisher_->publishCostmap(now);
}

}  // namespace costmap_2d
