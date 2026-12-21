#pragma once

/// @file
/// Scene: the road with the ego vehicle and the things on it and beside it: the vehicles that go round or are parked, and the fixtures, walls and
/// boxes that stand there. Where each of them is is a function of the time since the start; the whole scene repeats with the lap of the ego vehicle.

#include "soak_simulator/lidar.h"
#include "soak_simulator/route.h"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace soak_simulator {

/// A box whose centre is on a lane, along it.
struct Thing
{
    Lane   lane;
    double length, width, height;  ///< [m]
    bool   vehicle;                ///< or a fixture
};

class Scene
{
  public:
    static constexpr uint8_t VEHICLE_INTENSITY = 180;
    static constexpr uint8_t FIXTURE_INTENSITY = 90;

    /// @throws std::invalid_argument when a lane is not smooth, or a thing has no size.
    Scene(Route route, std::vector<Thing> things);

    const Route&              route() const { return route_; }
    const std::vector<Thing>& things() const { return things_; }

    /// The motion of the ego vehicle's base_link.
    Motion ego(int64_t elapsed_ns) const { return route_.at(elapsed_ns); }
    /// The motion of the centre of thing @p index.
    Motion motion(size_t index, int64_t elapsed_ns) const { return route_.at(elapsed_ns, things_[index].lane); }

    /// Puts the things into @p boxes, in their order: in the axes of the ego vehicle.
    void boxes(int64_t elapsed_ns, std::vector<Box>& boxes) const;

  private:
    Route              route_;
    std::vector<Thing> things_;
};

}  // namespace soak_simulator
