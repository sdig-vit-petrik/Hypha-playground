#pragma once

// A world for the tests: a map, the laser scans of a robot in it (the ray cast is this file's own,
// nothing of move_base), and a differential drive robot that obeys /cmd_vel exactly. The frames are
// those of nav2d_sim: the robot drives in `map`, the odom frame is offset from it, the laser is
// 3.2 cm behind the center of the base.

#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/LaserScan.h>

#include <hypha/hypha.h>

#include "move_base/transform.h"

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace move_base_test {

constexpr double kResolution = 0.05;
constexpr int    kWidth = 160;  // 8 m
constexpr int    kHeight = 120; // 6 m

struct Pose
{
    double x;
    double y;
    double yaw;
};

/// The laser on the base, and the odom frame in the map: both fixed.
constexpr Pose kMount{-0.032, 0.0, 0.0};
constexpr Pose kOdomInMap{0.4, -0.2, 0.15};

inline void fill(nav_msgs::OccupancyGrid& map, double x0, double y0, double x1, double y1, int8_t value = 100)
{
    for (int iy = static_cast<int>(y0 / kResolution); iy < static_cast<int>(std::ceil(y1 / kResolution)); ++iy) {
        for (int ix = static_cast<int>(x0 / kResolution); ix < static_cast<int>(std::ceil(x1 / kResolution)); ++ix) {
            if (ix >= 0 && iy >= 0 && ix < kWidth && iy < kHeight) {
                map.data[static_cast<size_t>(iy * kWidth + ix)] = value;
            }
        }
    }
}

/// An 8 m x 6 m room: a wall across its middle with a gap at the north, and a closed box in the
/// south east that no path leads into.
inline nav_msgs::OccupancyGrid room()
{
    nav_msgs::OccupancyGrid map;
    map.header.frame_id = "map";
    map.info.resolution = static_cast<float>(kResolution);
    map.info.width = kWidth;
    map.info.height = kHeight;
    map.info.origin.orientation.w = 1.0;
    map.data.assign(static_cast<size_t>(kWidth * kHeight), 0);
    fill(map, 0.0, 0.0, 8.0, 0.1);   // south
    fill(map, 0.0, 5.9, 8.0, 6.0);   // north
    fill(map, 0.0, 0.0, 0.1, 6.0);   // west
    fill(map, 7.9, 0.0, 8.0, 6.0);   // east
    fill(map, 4.0, 0.0, 4.1, 3.5);   // the wall, and its gap at y 3.5 to 5.9
    fill(map, 6.0, 0.5, 7.5, 0.6);   // the box: its walls, closed
    fill(map, 6.0, 1.5, 7.5, 1.6);
    fill(map, 6.0, 0.5, 6.1, 1.6);
    fill(map, 7.4, 0.5, 7.5, 1.6);
    return map;
}

/// The start, the goal in the room beyond the wall, and the goal in the closed box.
constexpr Pose kStart{1.5, 2.0, 0.0};
constexpr Pose kGoal{6.0, 3.0, 1.5707963};
constexpr Pose kBoxGoal{6.75, 1.05, 0.0};

inline bool occupied(const nav_msgs::OccupancyGrid& map, double x, double y)
{
    const int ix = static_cast<int>(std::floor(x / kResolution));
    const int iy = static_cast<int>(std::floor(y / kResolution));
    if (ix < 0 || iy < 0 || ix >= kWidth || iy >= kHeight) {
        return true;
    }
    return map.data[static_cast<size_t>(iy * kWidth + ix)] >= 65;
}

inline move_base::Transform planar(const Pose& pose)
{
    return move_base::Transform::fromPlanar(pose.x, pose.y, pose.yaw);
}

inline geometry_msgs::TransformStamped stamped(
    const move_base::Transform& t, const std::string& parent, const std::string& child, const hypha_msgs::RosTime& stamp)
{
    geometry_msgs::TransformStamped message;
    message.header.frame_id = parent;
    message.header.stamp = stamp;
    message.child_frame_id = child;
    message.transform = t.toMsg();
    return message;
}

/// The odom to base transform of a robot at @p base in the map.
inline move_base::Transform odomToBase(const Pose& base)
{
    return planar(kOdomInMap).inverse() * planar(base);
}

/// What the laser of the robot at @p base sees in @p truth: 360 beams, exact, range 0.12 to 3.5 m,
/// as the nav2d_sim laser; a beam that hits nothing reads inf.
inline sensor_msgs::LaserScan scanFrom(
    const nav_msgs::OccupancyGrid& truth, const Pose& base, const hypha_msgs::RosTime& stamp)
{
    constexpr double kMin = 0.12;
    constexpr double kMax = 3.5;
    sensor_msgs::LaserScan scan;
    scan.header.frame_id = "laser";
    scan.header.stamp = stamp;
    scan.angle_min = -M_PI;
    scan.angle_increment = 2.0 * M_PI / 360.0;
    scan.angle_max = scan.angle_min + 359 * scan.angle_increment;
    scan.range_min = static_cast<float>(kMin);
    scan.range_max = static_cast<float>(kMax);
    const move_base::Transform laser = planar(base) * planar(kMount);
    const double yaw = laser.yaw();
    scan.ranges.resize(360);
    for (size_t i = 0; i < 360; ++i) {
        const double angle = yaw + scan.angle_min + static_cast<double>(i) * scan.angle_increment;
        double range = std::numeric_limits<double>::infinity();
        for (double r = kMin; r <= kMax; r += 0.01) {
            if (occupied(truth, laser.origin().x + r * std::cos(angle), laser.origin().y + r * std::sin(angle))) {
                range = r;
                break;
            }
        }
        scan.ranges[i] = static_cast<float>(range);
    }
    return scan;
}

/// A differential drive robot in the map that obeys the command it is given, at once.
class Robot
{
  public:
    explicit Robot(const Pose& start) : pose(start)
    {
    }

    void advance(const geometry_msgs::Twist& cmd, double dt)
    {
        this->twist = cmd;
        const double yaw = this->pose.yaw + 0.5 * cmd.angular.z * dt;
        this->pose.x += cmd.linear.x * std::cos(yaw) * dt;
        this->pose.y += cmd.linear.x * std::sin(yaw) * dt;
        this->pose.yaw += cmd.angular.z * dt;
        this->travelled += std::fabs(cmd.linear.x) * dt;
        this->turned += cmd.angular.z * dt;
    }

    nav_msgs::Odometry odometry(const hypha_msgs::RosTime& stamp) const
    {
        nav_msgs::Odometry odom;
        odom.header.frame_id = "odom";
        odom.header.stamp = stamp;
        odom.child_frame_id = "base_link";
        const move_base::Transform t = odomToBase(this->pose);
        const geometry_msgs::Transform m = t.toMsg();
        odom.pose.pose.position.x = m.translation.x;
        odom.pose.pose.position.y = m.translation.y;
        odom.pose.pose.orientation = m.rotation;
        odom.twist.twist = this->twist;
        return odom;
    }

    Pose                  pose;
    geometry_msgs::Twist  twist;
    double                travelled{0.0};
    double                turned{0.0};  ///< the signed sum of the turns, in rad
};

}  // namespace move_base_test
