#include "soak_simulator/lidar.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace soak_simulator {

namespace {

constexpr double kTurn = 2.0 * std::numbers::pi;

/// The part of a line that is between -half and half on one axis, narrowed into [near, far]. False when there is none.
bool clip(double origin, double direction, double half, double& near, double& far)
{
    if (std::abs(direction) < 1e-12) {
        return std::abs(origin) <= half;
    }
    const double first = (-half - origin) / direction;
    const double second = (half - origin) / direction;
    near = std::max(near, std::min(first, second));
    far = std::min(far, std::max(first, second));
    return near <= far;
}

}  // namespace

Lidar::Lidar(const Parameters& parameters) : parameters_(parameters)
{
    const Parameters& p = parameters_;
    if (p.channels < 2 || p.azimuth_steps < 4 || p.channels > 1024 || p.azimuth_steps > 100000) {
        throw std::invalid_argument("a lidar has 2 to 1024 channels and 4 to 100000 azimuth steps");
    }
    if (!(p.elevation_min < p.elevation_max) || !(p.elevation_min > -kTurn / 4.0) || !(p.elevation_max < kTurn / 4.0)) {
        throw std::invalid_argument("the elevations of a lidar go up, between straight down and straight up");
    }
    if (!(p.z > 0.0) || !(p.range_min >= 0.0) || !(p.range_min < p.range_max) || !(p.range_stddev >= 0.0)) {
        throw std::invalid_argument("a lidar is above the ground, its ranges go up, and its noise is not negative");
    }

    for (size_t i = 0; i < p.channels; ++i) {
        const double elevation =
            p.elevation_min + (p.elevation_max - p.elevation_min) * static_cast<double>(i) / static_cast<double>(p.channels - 1);
        Channel channel{};
        channel.sine = std::sin(elevation);
        channel.cosine = std::cos(elevation);
        channel.tangent = std::tan(elevation);
        channel.ground = channel.tangent < 0.0 ? static_cast<float>(-p.z / channel.tangent) : std::numeric_limits<float>::infinity();
        channel.nearest = static_cast<float>(p.range_min * channel.cosine);
        channel.farthest = static_cast<float>(p.range_max * channel.cosine);
        channels_.push_back(channel);
    }
    for (size_t i = 0; i < p.azimuth_steps; ++i) {
        const double azimuth = kTurn * static_cast<double>(i) / static_cast<double>(p.azimuth_steps);
        directions_.push_back({std::cos(azimuth), std::sin(azimuth)});
    }
    distance_.resize(this->maxPoints());
    target_.resize(this->maxPoints());
}

void Lidar::castBox(const Box& box, int32_t index)
{
    const double half_length = box.length / 2.0;
    const double half_width = box.width / 2.0;
    const double to_x = box.x - parameters_.x;
    const double to_y = box.y - parameters_.y;
    if (std::hypot(to_x, to_y) - std::hypot(half_length, half_width) > parameters_.range_max) {
        return;
    }
    // the lidar in the axes of the box
    const double cosine = std::cos(box.heading);
    const double sine = std::sin(box.heading);
    const double origin_x = -(cosine * to_x + sine * to_y);
    const double origin_y = -(cosine * to_y - sine * to_x);
    if (std::abs(origin_x) <= half_length && std::abs(origin_y) <= half_width) {
        return;  // from inside a box nothing of it is seen
    }

    // the azimuths between its corners, about the azimuth of its centre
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
    const auto    steps = static_cast<int64_t>(directions_.size());
    const double  step = kTurn / static_cast<double>(steps);
    const int64_t first = static_cast<int64_t>(std::ceil((centre + right) / step));
    const int64_t last = static_cast<int64_t>(std::floor((centre + left) / step));

    for (int64_t i = first; i <= last; ++i) {
        const auto      azimuth = static_cast<size_t>(((i % steps) + steps) % steps);
        const Direction direction = directions_[azimuth];
        double          near = 0.0;
        double          far = std::numeric_limits<double>::infinity();
        if (!clip(origin_x, cosine * direction.cosine + sine * direction.sine, half_length, near, far) ||
            !clip(origin_y, cosine * direction.sine - sine * direction.cosine, half_width, near, far)) {
            continue;
        }
        float*   distance = &distance_[azimuth * channels_.size()];
        int32_t* target = &target_[azimuth * channels_.size()];
        for (size_t c = 0; c < channels_.size(); ++c) {
            // the ray meets the side, or passes over it and comes down on the top; below the ground it has met the ground before
            double at = near;
            if (parameters_.z + near * channels_[c].tangent > box.height) {
                at = channels_[c].tangent < 0.0 ? (box.height - parameters_.z) / channels_[c].tangent : std::numeric_limits<double>::infinity();
                if (at > far) {
                    continue;
                }
            }
            if (static_cast<float>(at) < distance[c]) {
                distance[c] = static_cast<float>(at);
                target[c] = index;
            }
        }
    }
}

size_t Lidar::cast(std::span<const Box> boxes, const Noise& noise, std::span<std::byte> points, std::span<uint32_t> hits)
{
    if (points.size() < this->maxPoints() * sizeof(LidarPoint) || hits.size() != boxes.size()) {
        throw std::length_error("lidar: no room for the points or for the hits of the boxes");
    }
    for (size_t azimuth = 0; azimuth < directions_.size(); ++azimuth) {
        std::transform(channels_.begin(), channels_.end(), &distance_[azimuth * channels_.size()],
                       [](const Channel& channel) { return channel.ground; });
    }
    std::ranges::fill(target_, GROUND);
    std::ranges::fill(hits, 0U);
    for (size_t i = 0; i < boxes.size(); ++i) {
        this->castBox(boxes[i], static_cast<int32_t>(i));
    }

    size_t written = 0;
    size_t ray = 0;
    for (const Direction& direction : directions_) {
        for (size_t c = 0; c < channels_.size(); ++c, ++ray) {
            const Channel& channel = channels_[c];
            const float    distance = distance_[ray];
            if (!(distance >= channel.nearest && distance <= channel.farthest)) {
                continue;
            }
            const double range = distance / channel.cosine + parameters_.range_stddev * noise.normal(ray);
            const double flat = range * channel.cosine;
            LidarPoint   point{};
            point.x = static_cast<float>(parameters_.x + flat * direction.cosine);
            point.y = static_cast<float>(parameters_.y + flat * direction.sine);
            point.z = static_cast<float>(parameters_.z + range * channel.sine);
            point.intensity = GROUND_INTENSITY;
            point.return_type = RETURN_TYPE;
            point.channel = static_cast<uint16_t>(c);
            if (target_[ray] != GROUND) {
                const auto box = static_cast<size_t>(target_[ray]);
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
