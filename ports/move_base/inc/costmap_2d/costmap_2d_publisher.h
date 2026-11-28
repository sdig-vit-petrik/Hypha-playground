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

#ifndef COSTMAP_2D_COSTMAP_2D_PUBLISHER_H
#define COSTMAP_2D_COSTMAP_2D_PUBLISHER_H

#include <costmap_2d/costmap_2d.h>
#include <hypha/hypha.h>
#include <map_msgs/OccupancyGridUpdate.h>
#include <nav_msgs/OccupancyGrid.h>

#include <optional>
#include <string>

namespace costmap_2d
{
/**
 * @class Costmap2DPublisher
 * @brief A tool to periodically publish visualization data from a Costmap2D
 *
 * Upstream advertised `costmap` and `costmap_updates` and sent the whole grid to each new
 * subscriber. Here publishCostmap() returns what it would have published, and the node sends it:
 * the whole grid when the size, the resolution or the origin changed (or with
 * always_send_full_costmap), the window that changed since the last one otherwise. There is no
 * on-subscription hook: a subscriber that joins late gets the latched last grid and the updates after
 * it, so a costmap that a late subscriber reads sets always_send_full_costmap.
 */
class Costmap2DPublisher
{
public:
  struct Publication
  {
    std::optional<nav_msgs::OccupancyGrid> grid;
    std::optional<map_msgs::OccupancyGridUpdate> update;
  };

  Costmap2DPublisher(Costmap2D* costmap, std::string global_frame, bool always_send_full_costmap = false);
  ~Costmap2DPublisher();

  /** @brief  Include the given bounds in the changed-rectangle. */
  void updateBounds(unsigned int x0, unsigned int xn, unsigned int y0, unsigned int yn)
  {
    x0_ = std::min(x0, x0_);
    xn_ = std::max(xn, xn_);
    y0_ = std::min(y0, y0_);
    yn_ = std::max(yn, yn_);
  }

  /**
   * @brief  What to publish now: the whole grid, or the window of the changes since the last call,
   *         or nothing when nothing changed.
   */
  Publication publishCostmap(hypha::Time now);

  /** @brief  The whole grid as a message (upstream: prepareGrid(), then the grid_ member). */
  nav_msgs::OccupancyGrid prepareGrid(hypha::Time now);

private:
  Costmap2D* costmap_;
  std::string global_frame_;
  unsigned int x0_, xn_, y0_, yn_;
  double saved_origin_x_, saved_origin_y_;
  nav_msgs::OccupancyGrid grid_;
  bool always_send_full_costmap_;
  static const char* cost_translation_table_;
};
}  // namespace costmap_2d

#endif  // COSTMAP_2D_COSTMAP_2D_PUBLISHER_H
