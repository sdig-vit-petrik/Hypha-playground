#pragma once

// A world for the tests: a map with no symmetry, a robot that drives through it, and the laser scans
// and the odometry it would produce. Nothing here is amcl: the ray cast of the scans is this file's own.

#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/OccupancyGrid.h>
#include <sensor_msgs/LaserScan.h>

#include <hypha/hypha.h>

#include "amcl/transform.h"

#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <vector>

namespace amcl_test {

constexpr double kResolution = 0.05;
constexpr int    kWidth = 240;   // 12 m
constexpr int    kHeight = 180;  // 9 m

/// A rectangle of occupied cells, in metres.
inline void fill(nav_msgs::OccupancyGrid& map, double x0, double y0, double x1, double y1)
{
    for (int iy = static_cast<int>(y0 / kResolution); iy < static_cast<int>(std::ceil(y1 / kResolution)); ++iy) {
        for (int ix = static_cast<int>(x0 / kResolution); ix < static_cast<int>(std::ceil(x1 / kResolution)); ++ix) {
            if (ix >= 0 && iy >= 0 && ix < kWidth && iy < kHeight) {
                map.data[static_cast<size_t>(iy * kWidth + ix)] = 100;
            }
        }
    }
}

/// A 12 m x 9 m hall: a wall round it, a wall across the left with a door, a pillar, a block, an alcove.
inline nav_msgs::OccupancyGrid hall()
{
    nav_msgs::OccupancyGrid map;
    map.header.frame_id = "map";
    map.info.resolution = static_cast<float>(kResolution);
    map.info.width = kWidth;
    map.info.height = kHeight;
    map.info.origin.orientation.w = 1.0;
    map.data.assign(static_cast<size_t>(kWidth * kHeight), 0);
    fill(map, 0.0, 0.0, 12.0, 0.1);    // south
    fill(map, 0.0, 8.9, 12.0, 9.0);    // north
    fill(map, 0.0, 0.0, 0.1, 9.0);     // west
    fill(map, 11.9, 0.0, 12.0, 9.0);   // east
    fill(map, 4.0, 0.0, 4.1, 3.6);     // the wall across the left, and its door at y 3.6 to 4.8
    fill(map, 4.0, 4.8, 4.1, 6.0);
    fill(map, 7.0, 2.0, 7.4, 2.4);     // a pillar
    fill(map, 8.5, 5.5, 9.5, 6.5);     // a block
    fill(map, 10.0, 0.0, 10.1, 2.5);   // an alcove in the south east
    fill(map, 10.0, 2.4, 12.0, 2.5);
    fill(map, 1.0, 7.2, 2.6, 7.3);     // a shelf in the north west
    fill(map, 5.5, 8.0, 6.0, 8.9);     // a column on the north wall
    return map;
}

/// The distance along the ray from (x, y) at @p angle to the first occupied cell, or max_range.
inline double rayCast(const nav_msgs::OccupancyGrid& map, double x, double y, double angle, double max_range)
{
    const double step = 0.01;
    for (double r = 0.0; r <= max_range; r += step) {
        const int ix = static_cast<int>(std::floor((x + r * std::cos(angle)) / kResolution));
        const int iy = static_cast<int>(std::floor((y + r * std::sin(angle)) / kResolution));
        if (ix < 0 || iy < 0 || ix >= kWidth || iy >= kHeight) {
            return max_range;
        }
        if (map.data[static_cast<size_t>(iy * kWidth + ix)] >= 65) {
            return r;
        }
    }
    return max_range;
}

/// A pose on the plane.
struct Pose
{
    double x, y, yaw;
};

/// What the laser sees from @p base (the pose of the base in the map), mounted at @p mount on the base.
inline sensor_msgs::LaserScan scanFrom(
    const nav_msgs::OccupancyGrid& map, const Pose& base, const Pose& mount, const hypha_msgs::RosTime& stamp,
    int beams = 360, double max_range = 10.0)
{
    const amcl::Transform laser = amcl::Transform::fromPlanar(base.x, base.y, base.yaw)
                                * amcl::Transform::fromPlanar(mount.x, mount.y, mount.yaw);
    sensor_msgs::LaserScan scan;
    scan.header.stamp = stamp;
    scan.header.frame_id = "laser";
    scan.angle_min = -static_cast<float>(M_PI);
    scan.angle_increment = static_cast<float>(2.0 * M_PI / beams);
    scan.angle_max = scan.angle_min + scan.angle_increment * static_cast<float>(beams - 1);
    scan.range_min = 0.1F;
    scan.range_max = static_cast<float>(max_range);
    for (int i = 0; i < beams; ++i) {
        const double angle = laser.yaw() + scan.angle_min + i * scan.angle_increment;
        scan.ranges.push_back(static_cast<float>(rayCast(map, laser.origin().x, laser.origin().y, angle, max_range)));
    }
    return scan;
}

/// The route of the robot through the hall, one pose per laser scan: 0.1 m or 0.1 rad at a time.
inline std::vector<Pose> route()
{
    std::vector<Pose> poses;
    Pose              pose{2.0, 2.0, M_PI / 2.0};
    poses.push_back(pose);
    const auto drive = [&](double distance) {
        const int steps = static_cast<int>(std::round(std::abs(distance) / 0.1));
        for (int i = 0; i < steps; ++i) {
            pose.x += 0.1 * std::cos(pose.yaw) * (distance < 0 ? -1.0 : 1.0);
            pose.y += 0.1 * std::sin(pose.yaw) * (distance < 0 ? -1.0 : 1.0);
            poses.push_back(pose);
        }
    };
    const auto turn = [&](double angle) {
        const int steps = static_cast<int>(std::round(std::abs(angle) / 0.1));
        for (int i = 0; i < steps; ++i) {
            pose.yaw += (angle < 0 ? -0.1 : 0.1);
            poses.push_back(pose);
        }
    };
    drive(4.5);              // up along x = 2, to y 6.5
    turn(-M_PI / 2.0 - 0.0);
    drive(5.0);              // across the top, to x 7
    turn(-M_PI / 2.0);
    drive(2.5);              // down, to y 4
    return poses;
}

/// The transform of the base in the odom frame, for a base at @p base in the map and an odom frame
/// that is at @p odom_in_map there.
inline amcl::Transform odomToBase(const Pose& base, const Pose& odom_in_map)
{
    return amcl::Transform::fromPlanar(odom_in_map.x, odom_in_map.y, odom_in_map.yaw).inverse()
         * amcl::Transform::fromPlanar(base.x, base.y, base.yaw);
}

inline geometry_msgs::TransformStamped stamped(
    const amcl::Transform& transform, const std::string& parent, const std::string& child,
    const hypha_msgs::RosTime& stamp)
{
    geometry_msgs::TransformStamped message;
    message.header.stamp = stamp;
    message.header.frame_id = parent;
    message.child_frame_id = child;
    message.transform = transform.toMsg();
    return message;
}

}  // namespace amcl_test
