#include "soak_simulator/lidar.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace soak_simulator {

namespace {

constexpr double kTurn = 2.0 * std::numbers::pi;

const Lidar::Parameters& checked(const Lidar::Parameters& p)
{
    if (p.channels < 2 || p.azimuth_steps < 4 || p.channels > 1024 || p.azimuth_steps > 100000) {
        throw std::invalid_argument("a lidar has 2 to 1024 channels and 4 to 100000 azimuth steps");
    }
    if (!(p.elevation_min < p.elevation_max) || !(p.elevation_min > -kTurn / 4.0) || !(p.elevation_max < kTurn / 4.0)) {
        throw std::invalid_argument("the elevations of a lidar go up, between straight down and straight up");
    }
    if (!(p.z > 0.0) || !(p.range_min >= 0.0) || !(p.range_min < p.range_max) || !(p.range_stddev >= 0.0)) {
        throw std::invalid_argument("a lidar is above the ground, its ranges go up, and its noise is not negative");
    }
    return p;
}

double elevationOf(const Lidar::Parameters& p, size_t channel)
{
    return p.elevation_min + (p.elevation_max - p.elevation_min) * static_cast<double>(channel) / static_cast<double>(p.channels - 1);
}

RayGrid gridOf(const Lidar::Parameters& p)
{
    std::vector<RayGrid::Direction> directions;
    for (size_t i = 0; i < p.azimuth_steps; ++i) {
        const double azimuth = kTurn * static_cast<double>(i) / static_cast<double>(p.azimuth_steps);
        directions.push_back({std::cos(azimuth), std::sin(azimuth)});
    }
    std::vector<double> slopes;
    for (size_t i = 0; i < p.channels; ++i) {
        slopes.push_back(std::tan(elevationOf(p, i)));
    }
    return {p.x, p.y, p.z, std::move(directions), std::move(slopes), p.range_max};
}

}  // namespace

Lidar::Lidar(const Parameters& parameters) : parameters_(checked(parameters)), grid_(gridOf(parameters_))
{
    for (size_t i = 0; i < parameters_.channels; ++i) {
        const double elevation = elevationOf(parameters_, i);
        const double cosine = std::cos(elevation);
        channels_.push_back({std::sin(elevation), cosine, static_cast<float>(parameters_.range_min * cosine), static_cast<float>(parameters_.range_max * cosine)});
    }
}

/// The azimuths between the corners of a box, about the azimuth of its centre.
RayGrid::Span Lidar::azimuthsOf(const Box& box) const
{
    const double half_length = box.length / 2.0;
    const double half_width = box.width / 2.0;
    const double to_x = box.x - parameters_.x;
    const double to_y = box.y - parameters_.y;
    const double cosine = std::cos(box.heading);
    const double sine = std::sin(box.heading);
    const double centre = std::atan2(to_y, to_x);
    double       right = 0.0;
    double       left = 0.0;
    for (const double along : {-half_length, half_length}) {
        for (const double beside : {-half_width, half_width}) {
            const double corner =
                std::atan2(to_y + sine * along + cosine * beside, to_x + cosine * along - sine * beside);
            const double turned = std::remainder(corner - centre, kTurn);
            right = std::min(right, turned);
            left = std::max(left, turned);
        }
    }
    const double step = kTurn / static_cast<double>(parameters_.azimuth_steps);
    return {static_cast<int64_t>(std::ceil((centre + right) / step)), static_cast<int64_t>(std::floor((centre + left) / step))};
}

size_t Lidar::cast(const GroundView& ground, std::span<const Box> boxes, const Noise& noise, std::span<std::byte> points, std::span<uint32_t> hits)
{
    if (points.size() < this->maxPoints() * sizeof(LidarPoint) || hits.size() != boxes.size()) {
        throw std::length_error("lidar: no room for the points or for the hits of the boxes");
    }
    std::ranges::fill(hits, 0U);
    grid_.cast(ground, boxes, [this](const Box& box) { return this->azimuthsOf(box); });

    size_t written = 0;
    size_t ray = 0;
    for (const RayGrid::Direction& direction : grid_.directions()) {
        for (size_t c = 0; c < channels_.size(); ++c, ++ray) {
            const Channel& channel = channels_[c];
            const float    distance = grid_.distance(ray);
            if (!(distance >= channel.nearest && distance <= channel.farthest)) {
                continue;
            }
            const double range = distance / channel.cosine + parameters_.range_stddev * noise.normal(ray);
            const double flat = range * channel.cosine;
            LidarPoint   point{};
            point.x = static_cast<float>(parameters_.x + flat * direction.x);
            point.y = static_cast<float>(parameters_.y + flat * direction.y);
            point.z = static_cast<float>(parameters_.z + range * channel.sine);
            point.intensity = GROUND_INTENSITY;
            point.return_type = RETURN_TYPE;
            point.channel = static_cast<uint16_t>(c);
            if (const int32_t target = grid_.target(ray); target != RayGrid::GROUND) {
                const auto box = static_cast<size_t>(target);
                point.intensity = boxes[box].intensity;
                ++hits[box];
            }
            std::memcpy(points.data() + written * sizeof(LidarPoint), &point, sizeof(LidarPoint));
            ++written;
        }
    }
    return written;
}

}  // namespace soak_simulator
