#pragma once

/// @file
/// City: a block of a city round the route, made from a seed. House fronts stand on both sides, two streets go through the block and cross the road
/// in the middle of its sides, and between the fronts are pavements, trees, parked cars, cyclists and people. What crosses the road does it at a time
/// at which nothing is in its way, and the cars of the cross streets come and go beyond the range of the lidar.
///
/// Meant for a route with four sides that are alike, of which the parts 1/8, 3/8, 5/8 and 7/8 are the middles, with a slow place on each side of a
/// middle (Route::Parameters::speed_waves = 8). Across the road, from the right to the left [m]:
///   front -9.6, people -8.6 to -7.0, trees -6.0, kerb -5.4, parked cars -4.2, cyclists -2.5, the ego vehicle 0,
///   the oncoming traffic 3.9, cyclists 6.3, parked cars 8.0, kerb 9.2, trees 9.8, people 10.8 to 12.4, front 13.4

#include "soak_simulator/scene.h"

#include <cstdint>
#include <vector>

namespace soak_simulator {

struct City
{
    /// The lane of the oncoming traffic [m] beside the line of the road.
    static constexpr double ONCOMING = 3.9;
    /// The kerbs of the road [m] beside its line, and of a cross street and its lanes beside the middle of the street.
    static constexpr double KERB_RIGHT = -5.4;
    static constexpr double KERB_LEFT = 9.2;
    static constexpr double STREET_KERB = 4.5;
    static constexpr double STREET_LANE = 1.9;

    struct Parameters
    {
        Terrain::Parameters ground;
        double              range;            ///< [m], of the lidar: what appears or vanishes is farther away
        int                 period_laps;      ///< the laps after which the scene repeats: the time for one round of a walker
        double              parked;           ///< the part of the places at the kerb that is taken
        uint32_t            pedestrians;      ///< on the pavements
        uint32_t            crossing_people;  ///< who wait at each of the eight crossings, and cross twice a period
        uint32_t            cyclists;
        uint32_t            cross_traffic;    ///< the vehicles that come out of the cross streets in a period
    };

    /// @param traffic the vehicles on the road, which the city takes over
    /// @throws std::invalid_argument for a route that is too narrow for the fronts, and as Terrain and Scene.
    City(const Route& route, const Parameters& parameters, std::vector<Thing> traffic, uint64_t seed);

    std::vector<Thing> things;
    Terrain            terrain;
    uint32_t           left_out{0};  ///< who would cross and found no time at which the road is free
};

/// True when two boxes on the ground, each made @p margin larger on every side, share a place, whatever their heights.
bool touch(const Box& a, const Box& b, double margin);

}  // namespace soak_simulator
