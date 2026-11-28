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

#include <costmap_2d/costmap_2d_publisher.h>
#include <costmap_2d/cost_values.h>
#include <hypha/message_stamp.h>

#include <array>
#include <mutex>

namespace costmap_2d
{

namespace
{
const std::array<char, 256>& translationTable()
{
  static const std::array<char, 256> table = [] {
    std::array<char, 256> t{};
    t[0] = 0;  // NO obstacle
    t[253] = 99;  // INSCRIBED obstacle
    t[254] = 100;  // LETHAL obstacle
    t[255] = -1;  // UNKNOWN
    // regular cost values scale the range 1 to 252 (inclusive) to fit into 1 to 98 (inclusive).
    for (int i = 1; i < 253; i++)
    {
      t[i] = char(1 + (97 * (i - 1)) / 251);
    }
    return t;
  }();
  return table;
}
}  // namespace

Costmap2DPublisher::Costmap2DPublisher(Costmap2D* costmap, std::string global_frame, bool always_send_full_costmap) :
    costmap_(costmap), global_frame_(std::move(global_frame)), always_send_full_costmap_(always_send_full_costmap)
{
  xn_ = yn_ = 0;
  x0_ = costmap_->getSizeInCellsX();
  y0_ = costmap_->getSizeInCellsY();
  saved_origin_x_ = costmap_->getOriginX();
  saved_origin_y_ = costmap_->getOriginY();
}

Costmap2DPublisher::~Costmap2DPublisher()
{
}

nav_msgs::OccupancyGrid Costmap2DPublisher::prepareGrid(hypha::Time now)
{
  std::unique_lock<Costmap2D::mutex_t> lock(*(costmap_->getMutex()));
  double resolution = costmap_->getResolution();

  grid_.header.frame_id = global_frame_;
  grid_.header.stamp = hypha::toRosTime(now);
  grid_.info.resolution = resolution;

  grid_.info.width = costmap_->getSizeInCellsX();
  grid_.info.height = costmap_->getSizeInCellsY();

  double wx, wy;
  costmap_->mapToWorld(0, 0, wx, wy);
  grid_.info.origin.position.x = wx - resolution / 2;
  grid_.info.origin.position.y = wy - resolution / 2;
  grid_.info.origin.position.z = 0.0;
  grid_.info.origin.orientation.w = 1.0;
  saved_origin_x_ = costmap_->getOriginX();
  saved_origin_y_ = costmap_->getOriginY();

  grid_.data.resize(static_cast<size_t>(grid_.info.width) * grid_.info.height);

  unsigned char* data = costmap_->getCharMap();
  const std::array<char, 256>& table = translationTable();
  for (unsigned int i = 0; i < grid_.data.size(); i++)
  {
    grid_.data[i] = table[data[i]];
  }
  return grid_;
}

Costmap2DPublisher::Publication Costmap2DPublisher::publishCostmap(hypha::Time now)
{
  Publication publication;
  std::unique_lock<Costmap2D::mutex_t> lock(*(costmap_->getMutex()));
  float resolution = costmap_->getResolution();

  if (always_send_full_costmap_ || grid_.info.resolution != resolution ||
      grid_.info.width != costmap_->getSizeInCellsX() ||
      grid_.info.height != costmap_->getSizeInCellsY() ||
      saved_origin_x_ != costmap_->getOriginX() ||
      saved_origin_y_ != costmap_->getOriginY())
  {
    lock.unlock();
    publication.grid = prepareGrid(now);
    lock.lock();
  }
  else if (x0_ < xn_)
  {
    map_msgs::OccupancyGridUpdate update;
    update.header.stamp = hypha::toRosTime(now);
    update.header.frame_id = global_frame_;
    update.x = x0_;
    update.y = y0_;
    update.width = xn_ - x0_;
    update.height = yn_ - y0_;
    update.data.resize(static_cast<size_t>(update.width) * update.height);

    const std::array<char, 256>& table = translationTable();
    unsigned int i = 0;
    for (unsigned int y = y0_; y < yn_; y++)
    {
      for (unsigned int x = x0_; x < xn_; x++)
      {
        unsigned char cost = costmap_->getCost(x, y);
        update.data[i++] = table[cost];
      }
    }
    publication.update = std::move(update);
  }

  xn_ = yn_ = 0;
  x0_ = costmap_->getSizeInCellsX();
  y0_ = costmap_->getSizeInCellsY();
  return publication;
}

}  // end namespace costmap_2d
