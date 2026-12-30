#pragma once

/// @file
/// Terrain: the height of the ground in the map: gentle hills, and pavements that stand a kerb above the road. A terrain of no hills and no pavement
/// is the flat ground z = 0.

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace soak_simulator {

struct Motion;

/// How a vehicle stands on the ground.
struct Attitude
{
    double z;      ///< [m], of base_link in the map
    double pitch;  ///< [rad] about its y axis: negative uphill
    double roll;   ///< [rad] about its x axis: positive when its left side is higher
};

class Terrain
{
  public:
    struct Parameters
    {
        double hill_height{0.0};   ///< [m], of a hill along x and of one along y
        double hill_length{100.0}; ///< [m], from top to top
        double kerb{0.0};          ///< [m]
    };
    /// A rectangle of the map [m].
    struct Area
    {
        double x_min, x_max, y_min, y_max;
    };

    Terrain() = default;
    /// The heights of @p area are computed here, once. Beyond it the ground goes on as at its edge.
    /// @param raised where the pavement is
    /// @throws std::invalid_argument for hills or an area that make no ground.
    Terrain(const Parameters& parameters, const Area& area, const std::function<bool(double x, double y)>& raised);

    bool              flat() const { return heights_.empty(); }
    const Parameters& parameters() const { return parameters_; }
    /// The height of the ground, pavements included. A kerb is a ramp as wide as a CELL.
    double height(double x, double y) const;
    /// How the vehicle with @p motion stands. It is on the road: its attitude is that of the hills.
    Attitude attitude(const Motion& motion) const;

    static constexpr double CELL = 0.25;  ///< [m]

  private:
    double hill(double at) const;

    Parameters         parameters_;
    double             x_min_{0.0}, y_min_{0.0};
    size_t             columns_{0}, rows_{0};
    std::vector<float> heights_;  // row by row
};

/// The ground as a vehicle sees it: heights above the plane that its wheels stand on, in the axes of the vehicle. The plane is taken for level: at a
/// slope of 4 % that moves what stands on it by 4 cm for each metre of its height, and far things by a thousandth of their distance.
class GroundView
{
  public:
    /// Flat.
    GroundView() = default;
    GroundView(const Terrain& terrain, const Motion& ego);

    bool   flat() const { return terrain_ == nullptr; }
    double height(double x, double y) const;

  private:
    const Terrain* terrain_{nullptr};
    double         x_{0.0}, y_{0.0}, cosine_{1.0}, sine_{0.0};
    double         z_{0.0}, ahead_{0.0}, left_{0.0};  // of the plane: its height at the vehicle and its slopes
};

}  // namespace soak_simulator
