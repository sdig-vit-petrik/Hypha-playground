#pragma once

// The service policy of the grid: the cloud of the stack is on `hypha::cloudQos`; the grid is one message of a size of its own (a
// grid of 300 x 300 cells of one byte), read by the viewers of the stack and by whatever plans on it.

#include <hypha/qos.h>

#include <nav_msgs/OccupancyGrid.h>

namespace autoware_probabilistic_occupancy_grid_map::policies {

inline constexpr hypha::Qos occupancy_grid{
    .name = "occupancy_grid", .publishers = 1, .subscribers = 4, .maxDepth = 3
};

}  // namespace autoware_probabilistic_occupancy_grid_map::policies

template <>
struct hypha::QosOf<nav_msgs::OccupancyGrid>
{
    static constexpr hypha::Qos value = autoware_probabilistic_occupancy_grid_map::policies::occupancy_grid;
};
