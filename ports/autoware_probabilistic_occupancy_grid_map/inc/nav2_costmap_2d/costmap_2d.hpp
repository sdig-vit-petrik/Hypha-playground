#pragma once

// hypha port: nav2_costmap_2d is not here. The core takes from `nav2_costmap_2d::Costmap2D` a grid of bytes with a resolution and
// an origin, and the few members that the occupancy grid maps use (UPSTREAM.md, "Stand-ins"); this is that, written for the port from
// the behaviour of Nav2's class (the sizes of a grid in metres, the cell of a world point, the copy of a region), not taken from it.

#include <algorithm>
#include <cstdint>
#include <cstring>

namespace nav2_costmap_2d
{
class Costmap2D
{
public:
  Costmap2D(
    unsigned int cells_size_x, unsigned int cells_size_y, double resolution, double origin_x,
    double origin_y, unsigned char default_value = 0)
  : size_x_(cells_size_x),
    size_y_(cells_size_y),
    resolution_(resolution),
    origin_x_(origin_x),
    origin_y_(origin_y),
    costmap_(new unsigned char[static_cast<size_t>(cells_size_x) * cells_size_y]),
    default_value_(default_value)
  {
    Costmap2D::resetMaps();
  }
  virtual ~Costmap2D() { delete[] costmap_; }
  Costmap2D(const Costmap2D &) = delete;
  Costmap2D & operator=(const Costmap2D &) = delete;

  /// The whole grid at the value of an unknown cell.
  virtual void resetMaps()
  {
    std::memset(costmap_, default_value_, static_cast<size_t>(size_x_) * size_y_);
  }

  /// Moves the grid to a new origin, keeping the cells that are still inside (the subclass of the core does it).
  virtual void updateOrigin(double, double) {}

  unsigned int getSizeInCellsX() const { return size_x_; }
  unsigned int getSizeInCellsY() const { return size_y_; }
  /// Nav2's size in metres: from the middle of the first cell to the middle of the last, plus half a cell.
  double getSizeInMetersX() const { return (size_x_ - 1 + 0.5) * resolution_; }
  double getSizeInMetersY() const { return (size_y_ - 1 + 0.5) * resolution_; }
  double getOriginX() const { return origin_x_; }
  double getOriginY() const { return origin_y_; }
  double getResolution() const { return resolution_; }

  unsigned char * getCharMap() const { return costmap_; }
  unsigned int getIndex(unsigned int mx, unsigned int my) const { return my * size_x_ + mx; }
  unsigned char getCost(unsigned int mx, unsigned int my) const { return costmap_[getIndex(mx, my)]; }

  /// The world coordinates of the middle of a cell.
  void mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const
  {
    wx = origin_x_ + (mx + 0.5) * resolution_;
    wy = origin_y_ + (my + 0.5) * resolution_;
  }

  /// Copies a region of one grid of bytes into another, line by line (the two may have rows of different lengths).
  template <typename data_type>
  void copyMapRegion(
    data_type * source_map, unsigned int sm_lower_left_x, unsigned int sm_lower_left_y,
    unsigned int sm_size_x, data_type * dest_map, unsigned int dm_lower_left_x,
    unsigned int dm_lower_left_y, unsigned int dm_size_x, unsigned int region_size_x,
    unsigned int region_size_y)
  {
    data_type * sm_index = source_map + sm_lower_left_y * sm_size_x + sm_lower_left_x;
    data_type * dm_index = dest_map + dm_lower_left_y * dm_size_x + dm_lower_left_x;
    for (unsigned int i = 0; i < region_size_y; ++i) {
      std::memcpy(dm_index, sm_index, region_size_x * sizeof(data_type));
      sm_index += sm_size_x;
      dm_index += dm_size_x;
    }
  }

protected:
  unsigned int size_x_;
  unsigned int size_y_;
  double resolution_;
  double origin_x_;
  double origin_y_;
  unsigned char * costmap_;
  unsigned char default_value_;
};
}  // namespace nav2_costmap_2d
