#include "soak_simulator/ray_grid.h"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace soak_simulator {

namespace {

/// The steps along ground that is not flat: a cell of the terrain near by, and a part of the distance farther away. The rings of 64
/// channels are farther apart than that: 0.3 m at 8 m and 1.4 m at 20 m.
constexpr double kNearStep = Terrain::CELL;
constexpr double kFarStep = 0.04;
/// The walk begins at this part of the distance of the first ring on flat ground: ground that is a fifth of the height of the rays higher is met.
constexpr double kFirstStep = 0.8;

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

RayGrid::RayGrid(double x, double y, double z, std::vector<Direction> directions, std::vector<double> slopes, double reach)
    : x_(x), y_(y), z_(z), reach_(reach), directions_(std::move(directions))
{
    for (const double rise : slopes) {
        slopes_.push_back({rise, rise < 0.0 ? static_cast<float>(-z / rise) : std::numeric_limits<float>::infinity()});
    }
    radii_.push_back(0.0);
    const double first = std::min(static_cast<double>(slopes_.front().ground), reach);
    for (double radius = kFirstStep * first; radius < reach; radius += std::max(kNearStep, kFarStep * radius)) {
        radii_.push_back(radius);
    }
    radii_.push_back(reach);
    front_.resize(directions_.size());
    distance_.resize(directions_.size() * slopes_.size());
    target_.resize(distance_.size());
}

void RayGrid::begin(std::span<const Box> boxes)
{
    std::ranges::fill(distance_, std::numeric_limits<float>::infinity());
    std::ranges::fill(front_, reach_);
    order_.resize(boxes.size());
    std::iota(order_.begin(), order_.end(), size_t{0});
    std::ranges::sort(order_, {}, [&](size_t i) { return std::hypot(boxes[i].x - x_, boxes[i].y - y_); });
}

void RayGrid::castGround(const GroundView& ground)
{
    for (size_t d = 0; d < directions_.size(); ++d) {
        float*     distance = &distance_[d * slopes_.size()];
        int32_t*   target = &target_[d * slopes_.size()];
        const auto meet = [&](size_t c, float at) {
            if (at < distance[c]) {
                distance[c] = at;
                target[c] = GROUND;
            }
        };
        if (ground.flat()) {
            for (size_t c = 0; c < slopes_.size(); ++c) {
                meet(c, slopes_[c].ground);
            }
            continue;
        }
        // Outwards, with the lowest ray that has not met the ground yet: those above it have not either. Between two places the ground is straight.
        const Direction direction = directions_[d];
        size_t          c = 0;
        double          before_radius = 0.0;
        double          before = ground.height(x_, y_);
        for (size_t i = 1; i < radii_.size() && c < slopes_.size() && before_radius < front_[d]; ++i) {
            const double radius = radii_[i];
            const double height = ground.height(x_ + radius * direction.x, y_ + radius * direction.y);
            for (; c < slopes_.size(); ++c) {
                const double above = z_ + radius * slopes_[c].rise - height;
                if (above > 0.0) {
                    break;
                }
                const double above_before = z_ + before_radius * slopes_[c].rise - before;
                meet(c, static_cast<float>(before_radius + (radius - before_radius) * above_before / (above_before - above)));
            }
            before_radius = radius;
            before = height;
        }
    }
}

void RayGrid::castBox(const Box& box, int32_t index, Span covered)
{
    const double half_length = box.length / 2.0;
    const double half_width = box.width / 2.0;
    const double to_x = box.x - x_;
    const double to_y = box.y - y_;
    if (std::hypot(to_x, to_y) - std::hypot(half_length, half_width) > reach_) {
        return;
    }
    // the place of the rays in the axes of the box
    const double cosine = std::cos(box.heading);
    const double sine = std::sin(box.heading);
    const double origin_x = -(cosine * to_x + sine * to_y);
    const double origin_y = -(cosine * to_y - sine * to_x);
    if (std::abs(origin_x) <= half_length && std::abs(origin_y) <= half_width) {
        return;  // from inside a box nothing of it is seen
    }

    const auto count = static_cast<int64_t>(directions_.size());
    for (int64_t i = covered.first; i <= covered.last; ++i) {
        const auto      d = static_cast<size_t>(((i % count) + count) % count);
        const Direction direction = directions_[d];
        double          near = 0.0;
        double          far = std::numeric_limits<double>::infinity();
        if (!clip(origin_x, cosine * direction.x + sine * direction.y, half_length, near, far) ||
            !clip(origin_y, cosine * direction.y - sine * direction.x, half_width, near, far) || near > front_[d]) {
            continue;
        }
        if (z_ + near * slopes_.front().rise >= box.bottom && z_ + near * slopes_.back().rise <= box.top) {
            front_[d] = near;
        }
        float*   distance = &distance_[d * slopes_.size()];
        int32_t* target = &target_[d * slopes_.size()];
        for (size_t c = 0; c < slopes_.size(); ++c) {
            // the ray meets the side, or passes over it and comes down on the top, or under it and goes up into the bottom; below the ground it has
            // met the ground before
            const double rise = slopes_[c].rise;
            const double height = z_ + near * rise;
            double       at = near;
            if (height > box.top) {
                at = rise < 0.0 ? (box.top - z_) / rise : std::numeric_limits<double>::infinity();
            } else if (height < box.bottom) {
                at = rise > 0.0 ? (box.bottom - z_) / rise : std::numeric_limits<double>::infinity();
            }
            if (at > far) {
                continue;
            }
            if (static_cast<float>(at) < distance[c]) {
                distance[c] = static_cast<float>(at);
                target[c] = index;
            }
        }
    }
}

}  // namespace soak_simulator
