#pragma once

/// @file
/// Lidar: a spinning lidar that stands level on the vehicle, as a ray cast of flat ground and upright boxes. The cloud is in base_link (z = 0 is
/// the ground) and is one instant: no ray is cast later than another, as in a cloud that was corrected for the motion.
///
/// The cost: the ground is one distance a channel, and a box is tested once for each azimuth it covers, not for each ray.

#include "soak_simulator/noise.h"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace soak_simulator {

/// An upright box on the ground.
struct Box
{
    double  x, y;                   ///< [m], the centre
    double  heading;                ///< [rad], of the length
    double  length, width, height;  ///< [m]
    uint8_t intensity;              ///< of its points
};

/// One point: autoware::point_types::PointXYZIRC, whose layout the ports require (autoware_ground_filter, sanity_check.cpp).
struct LidarPoint
{
    float    x, y, z;
    uint8_t  intensity;
    uint8_t  return_type;
    uint16_t channel;
};
static_assert(sizeof(LidarPoint) == 16);

class Lidar
{
  public:
    struct Parameters
    {
        double x, y, z;                       ///< [m], where it is in base_link
        size_t channels;                      ///< evenly from elevation_min to elevation_max
        size_t azimuth_steps;                 ///< the directions of a turn
        double elevation_min, elevation_max;  ///< [rad]
        double range_min, range_max;          ///< [m]
        double range_stddev;                  ///< [m], along the ray
    };

    static constexpr uint8_t GROUND_INTENSITY = 20;
    static constexpr uint8_t RETURN_TYPE = 1;  ///< autoware::point_types::ReturnType::SINGLE_STRONGEST

    /// @throws std::invalid_argument for parameters that make no lidar.
    explicit Lidar(const Parameters& parameters);

    /// The most points a cloud has: a point for each ray.
    size_t maxPoints() const { return parameters_.channels * parameters_.azimuth_steps; }

    /// Casts every ray at the ground and @p boxes (in base_link) and writes a LidarPoint for each that comes back into @p points, which has room
    /// for maxPoints(). @p hits is the number of points on each box: what the lidar sees of it behind the boxes in front.
    /// @return The number of points written.
    size_t cast(std::span<const Box> boxes, const Noise& noise, std::span<std::byte> points, std::span<uint32_t> hits);

  private:
    struct Channel
    {
        double sine, cosine, tangent;  // of the elevation
        float  ground;                 // the horizontal distance at which the ray meets the ground; infinity above the horizon
        float  nearest, farthest;      // the horizontal distances of range_min and range_max
    };
    struct Direction
    {
        double cosine, sine;  // of the azimuth
    };
    static constexpr int32_t GROUND = -1;

    void castBox(const Box& box, int32_t index);

    Parameters             parameters_;
    std::vector<Channel>   channels_;
    std::vector<Direction> directions_;
    // of each ray, direction by direction: the horizontal distance of what it meets, and the box that is
    std::vector<float>     distance_;
    std::vector<int32_t>   target_;
};

}  // namespace soak_simulator
