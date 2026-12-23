#pragma once

/// @file
/// Route: a closed road in the map, and where something that goes round it is at a time. The line of the road is a sum of harmonics (cosines and
/// sines of the angle 0 to 2 pi), so the position, the heading, the speed, the yaw rate and the acceleration are smooth everywhere, the end of a
/// lap included, and each is computed from its formula: nothing is integrated, and nothing drifts.

#include <cstdint>
#include <vector>

namespace soak_simulator {

/// Where something on the road is and how it moves, in the map.
struct Motion
{
    double x;             ///< [m]
    double y;             ///< [m]
    double heading;       ///< [rad], where it goes
    double speed;         ///< [m/s], along the heading, never negative
    double yaw_rate;      ///< [rad/s], anticlockwise
    double acceleration;  ///< [m/s^2], along the heading
};

/// How something goes round the road.
struct Lane
{
    double offset{0.0};  ///< [m] beside the line of the road, positive on the left of the direction of the road
    int    laps{1};      ///< the times round while the ego vehicle goes once; negative against the direction of the road, 0 parked
    double phase{0.0};   ///< the part of a lap it starts at, 0 to 1
    int    every{1};     ///< the laps of the ego vehicle in which it makes its own: 1 and 4 is a walk, once round in four laps
    bool   steady{false};  ///< it does not slow down where the traffic does. Its phase is then a place: a part of the angle of the line
};

class Route
{
  public:
    struct Parameters
    {
        int64_t             lap_ns{0};    ///< the time of a lap
        double              center_x{0.0};
        double              center_y{0.0};
        std::vector<double> x_cos, x_sin, y_cos, y_sin;  ///< [m], the harmonics 1, 2, ... of x and y
        double              speed_variation{0.0};        ///< 0 is a steady pace, 1 stops at the slowest places
        int                 speed_waves{1};              ///< the slow places of a lap
    };

    /// @throws std::invalid_argument for a lap that is not positive, a pace out of range or a line that has a cusp.
    explicit Route(Parameters parameters);

    /// @throws std::invalid_argument when @p offset beside the line is beyond the centre of a bend: a lane there turns back on itself.
    void checkLane(double offset) const;

    /// The motion in @p lane, @p elapsed_ns after the start (a time before the start is on the lap before). The same to the bit one or a million
    /// laps later: the time within the lap is taken in whole nanoseconds.
    Motion at(int64_t elapsed_ns, const Lane& lane = {}) const;

    int64_t lapNs() const { return parameters_.lap_ns; }

  private:
    /// The line at an angle: the position, the direction, and the length and the turn of the line for a radian, with their derivatives.
    struct Line
    {
        double x, y, heading;
        double length, length_rate;
        double turn, turn_rate;
    };
    Line line(double angle) const;

    Parameters parameters_;
};

}  // namespace soak_simulator
