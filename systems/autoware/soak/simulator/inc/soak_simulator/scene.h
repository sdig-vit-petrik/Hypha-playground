#pragma once

/// @file
/// Scene: the road with the ego vehicle, the ground, and the things on it and beside it: the traffic, the people, and what stands there. Where each
/// of them is is a function of the time since the start; the whole scene repeats after a whole number of laps of the ego vehicle.

#include "soak_simulator/lidar.h"
#include "soak_simulator/route.h"
#include "soak_simulator/terrain.h"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <variant>
#include <vector>

namespace soak_simulator {

enum class Kind : uint8_t { FIXTURE, TREE, CAR, TRUCK, BUS, BICYCLE, PEDESTRIAN };

/// A place in the map, for ever.
struct Spot
{
    double x, y;     ///< [m]
    double heading;  ///< [rad]
};

/// A straight way from one place to another at a steady pace, again in each period. With a way back it stands at each end until it leaves; without
/// one it is there only while it is on its way.
struct Walk
{
    double                 from_x, from_y, to_x, to_y;  ///< [m]
    int64_t                period_ns;
    int64_t                leave_ns, duration_ns;       ///< in the period
    std::optional<int64_t> back_ns;                     ///< when it leaves the other end
};

/// Something whose centre is on a lane along the road, on a spot or on a walk.
struct Thing
{
    std::variant<Lane, Spot, Walk> path;
    double                         length, width, height;  ///< [m]
    Kind                           kind;

    bool moves() const;
};

class Scene
{
  public:
    static constexpr uint8_t VEHICLE_INTENSITY = 180;
    static constexpr uint8_t FIXTURE_INTENSITY = 90;
    static constexpr uint8_t PERSON_INTENSITY = 60;  ///< and of a bicycle

    /// The crown of a tree is this high above the ground [m], so people and parked cars are under it.
    static constexpr double CROWN = 2.4;

    /// @throws std::invalid_argument when a lane is not smooth, a walk has no length, or a thing has no size.
    Scene(Route route, std::vector<Thing> things, Terrain terrain = {});

    const Route&              route() const { return route_; }
    const Terrain&            terrain() const { return terrain_; }
    const std::vector<Thing>& things() const { return things_; }

    /// The motion of the ego vehicle's base_link.
    Motion ego(int64_t elapsed_ns) const { return route_.at(elapsed_ns); }
    /// The motion of the centre of thing @p index, or nothing while it is not in the scene.
    std::optional<Motion> motion(size_t index, int64_t elapsed_ns) const { return motionOf(route_, things_[index], elapsed_ns); }
    static std::optional<Motion> motionOf(const Route& route, const Thing& thing, int64_t elapsed_ns);

    /// Puts the things into @p boxes, in the axes of the ego vehicle: one box for each part of a thing. @p owners is the index of the thing of each box.
    void boxes(int64_t elapsed_ns, std::vector<Box>& boxes, std::vector<size_t>& owners) const;

  private:
    Route              route_;
    std::vector<Thing> things_;
    Terrain            terrain_;
};

}  // namespace soak_simulator
