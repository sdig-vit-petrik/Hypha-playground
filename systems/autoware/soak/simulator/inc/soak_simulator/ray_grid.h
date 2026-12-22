#pragma once

/// @file
/// RayGrid: rays from one place, a fan of directions over the map with the same slopes in each, cast at the ground and at upright boxes. The lidar
/// has a direction for each azimuth and a slope for each channel; a camera that looks level has a direction for each column of its picture and a
/// slope for each row.
///
/// The cost: a box is tested once for each direction it covers, not for each ray, and the nearest boxes first, so that nothing is done behind a house
/// front that covers all slopes. Flat ground is one distance a slope; other ground is walked along once for each direction, up to that front.

#include "soak_simulator/terrain.h"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <utility>
#include <vector>

namespace soak_simulator {

/// An upright box on the ground, or above it.
struct Box
{
    double  x, y;                ///< [m], the centre
    double  heading;             ///< [rad], of the length
    double  length, width;       ///< [m]
    double  top;                 ///< [m], its z
    uint8_t intensity;           ///< of its points
    double  bottom{-std::numeric_limits<double>::infinity()};  ///< [m], its z: below the ground for what stands on it
};

class RayGrid
{
  public:
    /// How far a ray goes over the map for one unit of its distance. Not always 1: the distance of a camera is along its axis.
    struct Direction
    {
        double x, y;
    };
    /// The directions that a box may cover, the last included. They may be below 0 or beyond the end: the grid goes round.
    struct Span
    {
        int64_t first, last;
    };
    static constexpr int32_t GROUND = -1;  ///< the target of a ray that meets the ground

    /// @p slopes: how far a ray goes up for one unit of its distance, rising. @p reach: beyond this distance nothing is met.
    RayGrid(double x, double y, double z, std::vector<Direction> directions, std::vector<double> slopes, double reach);

    /// Casts every ray. @p covered(box) is the Span of a box; it may be too wide.
    template <typename Covered>
    void cast(const GroundView& ground, std::span<const Box> boxes, Covered&& covered)
    {
        this->begin(boxes);
        for (const size_t i : order_) {
            this->castBox(boxes[i], static_cast<int32_t>(i), covered(boxes[i]));
        }
        this->castGround(ground);
    }

    /// Of ray number direction x slopes + slope: the distance at which it meets something (infinity: nothing), and the index of the box or GROUND.
    float   distance(size_t ray) const { return distance_[ray]; }
    int32_t target(size_t ray) const { return target_[ray]; }

    const std::vector<Direction>& directions() const { return directions_; }
    size_t                        slopes() const { return slopes_.size(); }

  private:
    struct Slope
    {
        double rise;
        float  ground;  // the distance at which the ray meets flat ground; infinity above the horizon
    };

    void begin(std::span<const Box> boxes);
    void castBox(const Box& box, int32_t index, Span covered);
    void castGround(const GroundView& ground);

    double                 x_, y_, z_, reach_;
    std::vector<Direction> directions_;
    std::vector<Slope>     slopes_;
    std::vector<double>    radii_;  // where the ground is looked up along a direction
    std::vector<double>    front_;  // of a direction: where a box covers all slopes, so nothing behind it is seen
    std::vector<size_t>    order_;  // of the boxes, the nearest first
    // of each ray, direction by direction
    std::vector<float>     distance_;
    std::vector<int32_t>   target_;
};

}  // namespace soak_simulator
