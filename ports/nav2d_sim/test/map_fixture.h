#pragma once

// Occupancy grids for the tests: built in code, so a test states the geometry it checks.

#include <nav_msgs/OccupancyGrid.h>

#include <cmath>
#include <cstdint>
#include <functional>

namespace nav2d_sim_test {

/// A grid of @p width x @p height cells of @p resolution m with its origin at (@p ox, @p oy)
/// turned by @p yaw; @p value says each cell (ix, iy).
inline nav_msgs::OccupancyGrid makeGrid(
    uint32_t width, uint32_t height, double resolution, double ox, double oy, double yaw,
    const std::function<int8_t(uint32_t, uint32_t)>& value)
{
    nav_msgs::OccupancyGrid grid;
    grid.header.frame_id = "map";
    grid.info.resolution = static_cast<float>(resolution);
    grid.info.width = width;
    grid.info.height = height;
    grid.info.origin.position.x = ox;
    grid.info.origin.position.y = oy;
    grid.info.origin.orientation.z = std::sin(yaw / 2.0);
    grid.info.origin.orientation.w = std::cos(yaw / 2.0);
    grid.data.resize(static_cast<size_t>(width) * height);
    for (uint32_t iy = 0; iy < height; ++iy) {
        for (uint32_t ix = 0; ix < width; ++ix) {
            grid.data[static_cast<size_t>(iy) * width + ix] = value(ix, iy);
        }
    }
    return grid;
}

/// An empty room: free inside, a wall one cell thick round the edge. 20 m x 20 m at 0.1 m,
/// the origin at (-10, -10): the wall's inner face is 9.9 m from the center.
inline nav_msgs::OccupancyGrid room()
{
    return makeGrid(200, 200, 0.1, -10.0, -10.0, 0.0, [](uint32_t ix, uint32_t iy) -> int8_t {
        return (ix == 0 || iy == 0 || ix == 199 || iy == 199) ? 100 : 0;
    });
}

}  // namespace nav2d_sim_test
