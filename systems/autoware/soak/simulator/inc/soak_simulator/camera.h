#pragma once

/// @file
/// Camera: a camera that stands level on the vehicle and draws the ground and the upright boxes that the lidar hits. Each box is painted by what it is
/// (Look): a house has windows, a vehicle glass, wheels and lights, a person a head and legs, so that the detector of the stack finds some of them and
/// its results have something in them. The picture has the distortion that the camera info says, so the rectification of the stack has its work, and a
/// box is where the projection of the camera-lidar fusion looks for it.
///
/// It is cast with RayGrid at half the size and drawn out to the full one: the shapes are plain, and the detector takes the picture smaller still.

#include "soak_simulator/ray_grid.h"

#include <opencv2/core.hpp>

#include <cstdint>
#include <span>
#include <vector>

namespace soak_simulator {

enum class Look : uint8_t
{
    PLAIN,
    HOUSE,
    BODY,    ///< the lowest part of a vehicle: wheels on its sides, lights and a plate on its ends
    CABIN,   ///< the highest part of a car, and the cab of a truck: glass
    BUS,     ///< a body with a row of windows
    PERSON,
};

struct Paint
{
    cv::Vec3b colour;  // BGR
    Look      look;
};

class Camera
{
  public:
    struct Parameters
    {
        double x, y, z;       ///< [m], where it is in base_link
        double yaw;           ///< [rad], where it looks, about z of base_link
        int    width, height; ///< [pixel]
        double focal;         ///< [pixel], both ways; the middle of the picture is the axis
        double k1, k2;        ///< the radial distortion of the plumb bob model
        double range;         ///< [m], along the axis
    };

    /// @throws std::invalid_argument for parameters that make no camera.
    explicit Camera(const Parameters& parameters);

    const Parameters& parameters() const { return parameters_; }
    /// The pixel of the axis: the centre of the picture.
    double centreX() const { return (parameters_.width - 1) / 2.0; }
    double centreY() const { return (parameters_.height - 1) / 2.0; }

    /// Draws @p ground and @p boxes (in base_link), each with its paint. @return the picture, valid until the next.
    const cv::Mat& draw(const GroundView& ground, std::span<const Box> boxes, std::span<const Paint> paints);

  private:
    RayGrid::Span columnsOf(const Box& box) const;
    cv::Vec3b     colourAt(size_t column, size_t row, std::span<const Box> boxes, std::span<const Paint> paints) const;

    Parameters parameters_;
    double     cosine_, sine_;  // of the yaw
    int        columns_, rows_; // of the grid
    double     focal_;          // of the grid [pixel]: shorter than half the camera's, so that the distorted corners are in it
    RayGrid    grid_;           // the distances are along the axis
    std::vector<double> feet_;  // of each box: the ground under it [m]
    cv::Mat    cast_, picture_;
    cv::Mat    map_, map_fraction_;  // where each pixel of the picture is in the grid
};

}  // namespace soak_simulator
