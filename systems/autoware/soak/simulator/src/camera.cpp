#include "soak_simulator/camera.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <utility>

namespace soak_simulator {

namespace {

/// The grid sees this much more than the picture without its distortion.
constexpr double kMargin = 1.15;
const cv::Vec3b kSky{235, 206, 170};
const cv::Vec3b kRoad{92, 90, 88};
const cv::Vec3b kGlass{70, 55, 45};
const cv::Vec3b kRubber{28, 28, 28};
const cv::Vec3b kRim{165, 165, 165};
const cv::Vec3b kRearLight{40, 30, 215};
const cv::Vec3b kFrontLight{235, 245, 250};
const cv::Vec3b kPlate{225, 225, 225};
const cv::Vec3b kSkin{130, 160, 205};
const cv::Vec3b kTrousers{70, 50, 45};

const Camera::Parameters& checked(const Camera::Parameters& p)
{
    if (p.width < 16 || p.height < 16 || p.width > 8192 || p.height > 8192 || p.width % 2 != 0 || p.height % 2 != 0) {
        throw std::invalid_argument("a picture has 16 to 8192 pixels each way, an even number");
    }
    if (!(p.focal > 0.0) || !(p.z > 0.0) || !(p.range > 0.0)) {
        throw std::invalid_argument("a camera has a focal length and a range, and is above the ground");
    }
    if (!(std::abs(p.k1) <= 0.2) || !(std::abs(p.k2) <= 0.05)) {
        throw std::invalid_argument("the distortion of a camera is small: k1 up to 0.2, k2 up to 0.05");
    }
    return p;
}

cv::Vec3b shaded(const cv::Vec3b& colour, double shade)
{
    cv::Vec3b out;
    for (int i = 0; i < 3; ++i) {
        out[i] = cv::saturate_cast<uint8_t>(colour[i] * shade);
    }
    return out;
}

/// Where on a box a ray meets it: @p across the face from its middle, @p up from the ground under it [m].
struct Spot
{
    double across, up;
    double half;    // of the width of the face
    double height;  // of the box above that ground
    bool   end;     // the front or the back
    bool   front;
};

/// The colour of a spot of a box that looks like @p paint, before the shade of the face.
cv::Vec3b painted(const Paint& paint, const Spot& s)
{
    const auto of = [](double value, double step) { return value / step - std::floor(value / step); };
    const auto wheels = [&](double radius) -> std::optional<cv::Vec3b> {
        const double off = std::hypot(std::abs(s.across) - 0.6 * s.half, s.up - radius);
        if (off < 0.55 * radius) {
            return kRim;
        }
        return off < radius || s.up < 0.5 * radius ? std::optional(kRubber) : std::nullopt;  // below the sill it is dark
    };
    const auto ends = [&](double light) -> std::optional<cv::Vec3b> {
        if (std::abs(s.across) > 0.62 * s.half && std::abs(s.up - light) < 0.1) {
            return s.front ? kFrontLight : kRearLight;
        }
        if (std::abs(s.across) < 0.26 && std::abs(s.up - light + 0.18) < 0.06) {
            return kPlate;
        }
        return s.up < 0.3 ? std::optional(kRubber) : std::nullopt;
    };
    switch (paint.look) {
        case Look::HOUSE:
            if (of(s.across, 3.0) > 0.55 && of(s.height - s.up, 3.0) > 0.35 && of(s.height - s.up, 3.0) < 0.8) {
                return shaded(paint.colour, 0.4);
            }
            break;
        case Look::BODY: return (s.end ? ends(0.52) : wheels(0.33)).value_or(paint.colour);
        case Look::CABIN: {
            // the roof and the pillars stay in the colour of the vehicle
            const bool pillar = std::abs(s.across) > s.half - 0.08 || (!s.end && std::abs(s.across) < 0.05);
            return !pillar && s.up > 0.67 * s.height && s.up < s.height - 0.08 ? kGlass : paint.colour;
        }
        case Look::BUS:
            if (s.up > 0.45 * s.height && s.up < 0.85 * s.height && (s.end || of(s.across, 1.5) > 0.08) && std::abs(s.across) < s.half - 0.1) {
                return kGlass;
            }
            return (s.end ? ends(0.7) : wheels(0.48)).value_or(paint.colour);
        case Look::PERSON:
            return s.up > 0.86 * s.height ? kSkin : s.up < 0.47 * s.height ? kTrousers : paint.colour;
        case Look::PLAIN: break;
    }
    return paint.colour;
}

RayGrid gridOf(const Camera::Parameters& p, int columns, int rows, double focal)
{
    // The distance is along the axis, so a direction is one along it and what the column is beside it, and a slope is the same in every column.
    std::vector<RayGrid::Direction> directions;
    for (int column = 0; column < columns; ++column) {
        const double left = ((columns - 1) / 2.0 - column) / focal;
        directions.push_back({std::cos(p.yaw) - left * std::sin(p.yaw), std::sin(p.yaw) + left * std::cos(p.yaw)});
    }
    std::vector<double> slopes;
    for (int row = rows - 1; row >= 0; --row) {
        slopes.push_back(((rows - 1) / 2.0 - row) / focal);
    }
    return {p.x, p.y, p.z, std::move(directions), std::move(slopes), p.range};
}

}  // namespace

Camera::Camera(const Parameters& parameters)
    : parameters_(checked(parameters)),
      cosine_(std::cos(parameters.yaw)),
      sine_(std::sin(parameters.yaw)),
      columns_(parameters.width / 2),
      rows_(parameters.height / 2),
      focal_(parameters.focal / 2.0 / kMargin),
      grid_(gridOf(parameters, columns_, rows_, focal_)),
      cast_(rows_, columns_, CV_8UC3)
{
    // The place of each pixel without the distortion: x = x_d / (1 + k1 r^2 + k2 r^4) of itself, which settles in a few turns.
    cv::Mat map_x(parameters_.height, parameters_.width, CV_32FC1);
    cv::Mat map_y(parameters_.height, parameters_.width, CV_32FC1);
    for (int v = 0; v < parameters_.height; ++v) {
        for (int u = 0; u < parameters_.width; ++u) {
            const double x_distorted = (u - this->centreX()) / parameters_.focal;
            const double y_distorted = (v - this->centreY()) / parameters_.focal;
            double       x = x_distorted;
            double       y = y_distorted;
            for (int turn = 0; turn < 20; ++turn) {
                const double squared = x * x + y * y;
                const double scale = 1.0 + squared * (parameters_.k1 + squared * parameters_.k2);
                x = x_distorted / scale;
                y = y_distorted / scale;
            }
            map_x.at<float>(v, u) = static_cast<float>((columns_ - 1) / 2.0 + focal_ * x);
            map_y.at<float>(v, u) = static_cast<float>((rows_ - 1) / 2.0 + focal_ * y);
        }
    }
    cv::convertMaps(map_x, map_y, map_, map_fraction_, CV_16SC2);
}

/// The columns of the circle round a box. All of them when the camera stands in it.
RayGrid::Span Camera::columnsOf(const Box& box) const
{
    const double to_x = box.x - parameters_.x;
    const double to_y = box.y - parameters_.y;
    const double ahead = cosine_ * to_x + sine_ * to_y;
    const double left = cosine_ * to_y - sine_ * to_x;
    const double radius = std::hypot(box.length, box.width) / 2.0;
    if (ahead + radius <= 0.0) {
        return {0, -1};
    }
    const double nearest = ahead - radius;
    if (nearest < 0.1) {
        return {0, columns_ - 1};
    }
    const double farthest = ahead + radius;
    const double most_left = left + radius;
    const double most_right = left - radius;
    const double middle = (columns_ - 1) / 2.0;
    const double first = middle - focal_ * most_left / (most_left > 0.0 ? nearest : farthest);
    const double last = middle - focal_ * most_right / (most_right < 0.0 ? nearest : farthest);
    return {static_cast<int64_t>(std::max(0.0, std::floor(first))), static_cast<int64_t>(std::min(columns_ - 1.0, std::ceil(last)))};
}

cv::Vec3b Camera::colourAt(size_t column, size_t row, std::span<const Box> boxes, std::span<const Paint> paints) const
{
    const size_t ray = (column + 1) * grid_.slopes() - 1 - row;
    const double distance = grid_.distance(ray);
    if (!(distance <= parameters_.range)) {
        return kSky;
    }
    const double haze = 1.0 - 0.3 * distance / parameters_.range;  // far things are paler
    const auto   pale = [&](const cv::Vec3b& colour) {
        cv::Vec3b out;
        for (int i = 0; i < 3; ++i) {
            out[i] = cv::saturate_cast<uint8_t>(haze * colour[i] + (1.0 - haze) * kSky[i]);
        }
        return out;
    };
    const int32_t target = grid_.target(ray);
    if (target == RayGrid::GROUND) {
        return pale(kRoad);
    }

    // where on the box it is
    const auto                index = static_cast<size_t>(target);
    const Box&                box = boxes[index];
    const RayGrid::Direction& direction = grid_.directions()[column];
    const double              rise = ((rows_ - 1) / 2.0 - static_cast<double>(row)) / focal_;
    const double              dx = parameters_.x + distance * direction.x - box.x;
    const double              dy = parameters_.y + distance * direction.y - box.y;
    const double              z = parameters_.z + distance * rise;
    const double              along = std::cos(box.heading) * dx + std::sin(box.heading) * dy;
    const double              beside = std::cos(box.heading) * dy - std::sin(box.heading) * dx;
    if (z > box.top - 1e-3 * distance - 1e-3) {
        return pale(shaded(paints[index].colour, 1.15));  // the top
    }
    const bool end = box.length / 2.0 - std::abs(along) < box.width / 2.0 - std::abs(beside);
    const Spot spot{end ? beside : along, z - feet_[index], (end ? box.width : box.length) / 2.0, box.top - feet_[index], end, along > 0.0};
    return pale(shaded(painted(paints[index], spot), end ? 0.75 : 0.9));
}

const cv::Mat& Camera::draw(const GroundView& ground, std::span<const Box> boxes, std::span<const Paint> paints)
{
    if (paints.size() != boxes.size()) {
        throw std::length_error("camera: a paint for each box");
    }
    feet_.clear();
    for (const Box& box : boxes) {
        feet_.push_back(ground.height(box.x, box.y));
    }
    grid_.cast(ground, boxes, [this](const Box& box) { return this->columnsOf(box); });
    for (int row = 0; row < rows_; ++row) {
        cv::Vec3b* const pixels = cast_.ptr<cv::Vec3b>(row);
        for (int column = 0; column < columns_; ++column) {
            pixels[column] = this->colourAt(static_cast<size_t>(column), static_cast<size_t>(row), boxes, paints);
        }
    }
    cv::remap(cast_, picture_, map_, map_fraction_, cv::INTER_LINEAR, cv::BORDER_REPLICATE);
    return picture_;
}

}  // namespace soak_simulator
