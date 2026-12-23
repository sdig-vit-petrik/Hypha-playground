#include "soak_simulator/scene.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace soak_simulator {

namespace {

/// A box of a thing: its centre along the thing, its size, and from where to where it is above the ground.
struct Part
{
    double along, length, width, bottom, top;
};

constexpr double kGround = -std::numeric_limits<double>::infinity();

using Parts = std::array<Part, 3>;

/// The parts of @p thing in @p parts. @return how many
size_t partsOf(const Thing& thing, Parts& parts)
{
    const double length = thing.length;
    const double width = thing.width;
    const double height = thing.height;
    switch (thing.kind) {
        case Kind::CAR:
            // The bumpers, the bonnet and the boot, and the cabin: steps of 0.6 m, for the slopes of a real one. With one step of 1.3 m from the
            // bumper to the cabin the clustering of the stack makes two things of a car ahead.
            parts = {{{0.0, length, width, kGround, 0.45 * height},
                      {-0.04 * length, 0.83 * length, width, kGround, 0.65 * height},
                      {-0.08 * length, 0.64 * length, 0.9 * width, kGround, height}}};
            return 3;
        case Kind::TRUCK:  // the cab and the load
            parts = {{{0.375 * length, 0.25 * length, width, kGround, 0.85 * height}, {-0.15 * length, 0.7 * length, width, kGround, height}}};
            return 2;
        case Kind::BICYCLE:  // the bicycle and the rider
            parts = {{{0.0, length, 0.2, kGround, 0.55 * height}, {-0.05 * length, 0.3 * length, width, kGround, height}}};
            return 2;
        case Kind::TREE:  // the trunk and the crown
            parts = {{{0.0, 0.3, 0.3, kGround, Scene::CROWN}, {0.0, length, width, Scene::CROWN, height}}};
            return 2;
        case Kind::FIXTURE:
        case Kind::BUS:
        case Kind::PEDESTRIAN: break;
    }
    parts[0] = {0.0, length, width, kGround, height};
    return 1;
}

uint8_t intensityOf(Kind kind)
{
    switch (kind) {
        case Kind::CAR:
        case Kind::TRUCK:
        case Kind::BUS: return Scene::VEHICLE_INTENSITY;
        case Kind::BICYCLE:
        case Kind::PEDESTRIAN: return Scene::PERSON_INTENSITY;
        case Kind::FIXTURE:
        case Kind::TREE: break;
    }
    return Scene::FIXTURE_INTENSITY;
}

/// @p time - @p begin in a circle of @p period: how long ago the last begin was
int64_t since(int64_t begin, int64_t time, int64_t period)
{
    const int64_t past = (time - begin) % period;
    return past < 0 ? past + period : past;
}

std::optional<Motion> motionOf(const Walk& walk, int64_t elapsed_ns)
{
    const double  dx = walk.to_x - walk.from_x;
    const double  dy = walk.to_y - walk.from_y;
    const double  speed = std::hypot(dx, dy) / (static_cast<double>(walk.duration_ns) * 1e-9);
    const double  heading = std::atan2(dy, dx);
    const int64_t gone = since(walk.leave_ns, elapsed_ns, walk.period_ns);
    if (gone < walk.duration_ns) {
        const double part = static_cast<double>(gone) / static_cast<double>(walk.duration_ns);
        return Motion{walk.from_x + part * dx, walk.from_y + part * dy, heading, speed, 0.0, 0.0};
    }
    if (!walk.back_ns.has_value()) {
        return std::nullopt;
    }
    const double  back_heading = std::atan2(-dy, -dx);
    const int64_t returned = since(*walk.back_ns, elapsed_ns, walk.period_ns);
    if (returned < walk.duration_ns) {
        const double part = static_cast<double>(returned) / static_cast<double>(walk.duration_ns);
        return Motion{walk.to_x - part * dx, walk.to_y - part * dy, back_heading, speed, 0.0, 0.0};
    }
    if (gone < returned) {
        return Motion{walk.to_x, walk.to_y, heading, 0.0, 0.0, 0.0};
    }
    return Motion{walk.from_x, walk.from_y, back_heading, 0.0, 0.0, 0.0};
}

}  // namespace

bool Thing::moves() const
{
    const Lane* lane = std::get_if<Lane>(&path);
    return lane != nullptr ? lane->laps != 0 : std::holds_alternative<Walk>(path);
}

Scene::Scene(Route route, std::vector<Thing> things, Terrain terrain) : route_(std::move(route)), things_(std::move(things)), terrain_(std::move(terrain))
{
    for (const Thing& thing : things_) {
        if (!(thing.length > 0.0 && thing.width > 0.0 && thing.height > 0.0)) {
            throw std::invalid_argument("a vehicle or a fixture has a length, a width and a height");
        }
        if (const Lane* lane = std::get_if<Lane>(&thing.path)) {
            route_.checkLane(lane->offset);
        } else if (const Walk* walk = std::get_if<Walk>(&thing.path)) {
            const bool way = std::hypot(walk->to_x - walk->from_x, walk->to_y - walk->from_y) > 0.0;
            // on its way there and back in one period, one after the other
            const int64_t back = walk->back_ns.has_value() ? since(walk->leave_ns, *walk->back_ns, walk->period_ns) : walk->duration_ns;
            const int64_t busy = walk->back_ns.has_value() ? walk->duration_ns : 0;
            if (!way || walk->duration_ns <= 0 || back < walk->duration_ns || back + busy > walk->period_ns) {
                throw std::invalid_argument("a walk has a length and a duration, and its way back is after its way there");
            }
        }
    }
}

std::optional<Motion> Scene::motionOf(const Route& route, const Thing& thing, int64_t elapsed_ns)
{
    if (const Lane* lane = std::get_if<Lane>(&thing.path)) {
        return route.at(elapsed_ns, *lane);
    }
    if (const Walk* walk = std::get_if<Walk>(&thing.path)) {
        return soak_simulator::motionOf(*walk, elapsed_ns);
    }
    const Spot& spot = std::get<Spot>(thing.path);
    return Motion{spot.x, spot.y, spot.heading, 0.0, 0.0, 0.0};
}

void Scene::boxes(int64_t elapsed_ns, std::vector<Box>& boxes, std::vector<size_t>& owners) const
{
    const Motion     ego = this->ego(elapsed_ns);
    const GroundView ground(terrain_, ego);
    const double     cosine = std::cos(ego.heading);
    const double     sine = std::sin(ego.heading);
    boxes.clear();
    owners.clear();
    Parts parts{};
    for (size_t i = 0; i < things_.size(); ++i) {
        const std::optional<Motion> at = this->motion(i, elapsed_ns);
        if (!at.has_value()) {
            continue;
        }
        const double dx = at->x - ego.x;
        const double dy = at->y - ego.y;
        const double x = cosine * dx + sine * dy;
        const double y = cosine * dy - sine * dx;
        const double z = ground.height(x, y);
        const double heading = at->heading - ego.heading;
        const size_t count = partsOf(things_[i], parts);
        for (size_t p = 0; p < count; ++p) {
            const Part& part = parts[p];
            boxes.push_back({x + part.along * std::cos(heading), y + part.along * std::sin(heading), heading, part.length, part.width, z + part.top,
                             intensityOf(things_[i].kind), z + part.bottom});
            owners.push_back(i);
        }
    }
}

}  // namespace soak_simulator
