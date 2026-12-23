#include "soak_simulator/city.h"

#include "soak_simulator/noise.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <span>
#include <stdexcept>
#include <utility>

namespace soak_simulator {

namespace {

constexpr double kTurn = 2.0 * std::numbers::pi;

/// One side of the road: the offsets from its line [m].
struct Side
{
    double                cyclists, parked, kerb, trees;
    std::array<double, 3> people;  // the first two walk in the direction of the road, the third against it
    double                front;
    int                   direction;  // of the traffic
};
constexpr Side kRight{-2.5, -4.2, -5.4, -6.0, {-7.0, -7.8, -8.6}, -9.6, 1};
constexpr Side kLeft{6.3, 8.0, 9.2, 9.8, {10.8, 11.6, 12.4}, 13.4, -1};

/// A cross street, from its middle [m].
constexpr double kStreetLane = 1.9;
constexpr double kStreetKerb = 4.5;
constexpr double kStreetFront = 7.5;
constexpr double kStreetSpeed = 8.0;  // [m/s]

constexpr double kWalkingSpeed = 1.4;    // [m/s]
constexpr double kCrossingAhead = 7.0;   // [m], of the crossing beyond the place where the traffic stops
constexpr double kAside = 1.3;           // [m], between two who wait at a crossing
constexpr double kHouseDepth = 10.0;
constexpr double kMargin = 0.3;          // [m], round each of two things that pass each other
constexpr int64_t kLook = 100'000'000;   // [ns], between two looks at whether they do

/// What the crop box filter cuts out of the cloud.
constexpr Box kEgo{0.0, 0.0, 0.0, 6.0, 3.0, 2.0, 0};

/// Random numbers that are the same on every machine.
class Dice
{
  public:
    explicit Dice(uint64_t seed) : state_(mix(seed)) {}
    double uniform(double low, double high) { return low + (high - low) * static_cast<double>(mix(++state_) >> 11U) * 0x1.0p-53; }
    bool   chance(double part) { return this->uniform(0.0, 1.0) < part; }

  private:
    uint64_t state_;
};

/// A line of places that knows its length.
class Row
{
  public:
    explicit Row(std::vector<Spot> spots) : spots_(std::move(spots))
    {
        along_.push_back(0.0);
        for (size_t i = 1; i < spots_.size(); ++i) {
            along_.push_back(along_.back() + std::hypot(spots_[i].x - spots_[i - 1].x, spots_[i].y - spots_[i - 1].y));
        }
    }
    double length() const { return along_.back(); }
    Spot   at(double along) const
    {
        const auto   next = std::clamp(std::upper_bound(along_.begin(), along_.end(), along) - along_.begin(), std::ptrdiff_t{1}, std::ssize(along_) - 1);
        const Spot&  a = spots_[static_cast<size_t>(next - 1)];
        const Spot&  b = spots_[static_cast<size_t>(next)];
        const double from = along_[static_cast<size_t>(next - 1)];
        const double part = (along - from) / (along_[static_cast<size_t>(next)] - from);
        return {a.x + part * (b.x - a.x), a.y + part * (b.y - a.y), a.heading + part * std::remainder(b.heading - a.heading, kTurn)};
    }

  private:
    std::vector<Spot>   spots_;
    std::vector<double> along_;
};

/// @p ahead [m] along and @p left [m] beside @p spot.
Spot beside(const Spot& spot, double ahead, double left)
{
    return {spot.x + ahead * std::cos(spot.heading) - left * std::sin(spot.heading), spot.y + ahead * std::sin(spot.heading) + left * std::cos(spot.heading),
            spot.heading};
}

/// Where (x, y) is in the axes of @p spot: ahead of it and to its left.
std::pair<double, double> seenFrom(const Spot& spot, double x, double y)
{
    const double dx = x - spot.x;
    const double dy = y - spot.y;
    return {std::cos(spot.heading) * dx + std::sin(spot.heading) * dy, std::cos(spot.heading) * dy - std::sin(spot.heading) * dx};
}

/// The cells of the map that belong to the road, and those between its fronts.
class RoadMap
{
  public:
    enum Zone : uint8_t { OUTSIDE = 0, STREET = 1, ROAD = 2 };  // of the pavement and the road, the road

    RoadMap(const Route& route, double margin)
    {
        constexpr double STEP = 0.1;  // [m], less than a cell
        const Row        line = routeRow(route, 0.0);
        const auto       places = static_cast<size_t>(line.length() / STEP) + 1;
        area = {1e9, -1e9, 1e9, -1e9};
        for (size_t i = 0; i < places; ++i) {
            const Spot spot = line.at(static_cast<double>(i) * STEP);
            area = {std::min(area.x_min, spot.x), std::max(area.x_max, spot.x), std::min(area.y_min, spot.y), std::max(area.y_max, spot.y)};
        }
        area = {area.x_min - margin, area.x_max + margin, area.y_min - margin, area.y_max + margin};
        columns_ = static_cast<size_t>((area.x_max - area.x_min) / Terrain::CELL) + 2;
        zones_.assign(columns_ * (static_cast<size_t>((area.y_max - area.y_min) / Terrain::CELL) + 2), OUTSIDE);
        const double right = kRight.front + kMargin;
        const auto   steps = static_cast<size_t>((kLeft.front - kMargin - right) / STEP);
        for (size_t i = 0; i < places; ++i) {
            const Spot spot = line.at(static_cast<double>(i) * STEP);
            for (size_t j = 0; j <= steps; ++j) {
                const double offset = right + static_cast<double>(j) * STEP;
                const Spot   at = beside(spot, 0.0, offset);
                uint8_t&     zone = zones_[this->cell(at.x, at.y)];
                zone = std::max(zone, static_cast<uint8_t>(offset > kRight.kerb && offset < kLeft.kerb ? ROAD : STREET));
            }
        }
    }

    static Row routeRow(const Route& route, double offset)
    {
        constexpr int     PLACES = 7200;
        std::vector<Spot> spots;
        for (int i = 0; i <= PLACES; ++i) {
            const Motion at = route.at(0, {offset, 0, static_cast<double>(i) / PLACES, 1, true});
            spots.push_back({at.x, at.y, at.heading});
        }
        return Row(std::move(spots));
    }

    uint8_t zone(double x, double y) const { return zones_[this->cell(x, y)]; }

    Terrain::Area area{};

  private:
    size_t cell(double x, double y) const
    {
        const double column = std::round((std::clamp(x, area.x_min, area.x_max) - area.x_min) / Terrain::CELL);
        const double row = std::round((std::clamp(y, area.y_min, area.y_max) - area.y_min) / Terrain::CELL);
        return static_cast<size_t>(row) * columns_ + static_cast<size_t>(column);
    }

    size_t               columns_{0};
    std::vector<uint8_t> zones_;
};

Box boxOf(const Thing& thing, const Motion& at)
{
    return {at.x, at.y, at.heading, thing.length, thing.width, thing.height, 0};
}

class Builder
{
  public:
    Builder(const Route& route, const City::Parameters& parameters, std::vector<Thing> traffic, uint64_t seed)
        : route_(route), p_(parameters), dice_(seed), map_(route, parameters.range + kStreetFront), period_ns_(route.lapNs() * parameters.period_laps),
          things_(std::move(traffic))
    {
        for (const double part : {0.125, 0.375}) {  // from the middle of a side to the middle of the opposite one
            const Motion a = route.at(0, {0.0, 0, part, 1, true});
            const Motion b = route.at(0, {0.0, 0, part + 0.5, 1, true});
            streets_.push_back({{(a.x + b.x) / 2.0, (a.y + b.y) / 2.0, std::atan2(b.y - a.y, b.x - a.x)},
                                std::hypot(b.x - a.x, b.y - a.y) / 2.0 + parameters.range + 10.0});
        }
        const Row    line = RoadMap::routeRow(route, 0.0);
        const double wave = static_cast<double>(CROSSINGS);
        for (size_t i = 0; i < CROSSINGS; ++i) {
            // the angle of a slow place is that of an odd part of a wave, slow or steady
            const Motion stop = route.at(0, {0.0, 0, (static_cast<double>(i) + 0.5) / wave, 1, true});
            double       along = 0.0;
            double       nearest = 1e9;
            for (double s = 0.0; s < line.length(); s += 0.1) {
                const Spot   at = line.at(s);
                const double apart = std::hypot(at.x - stop.x, at.y - stop.y);
                if (apart < nearest) {
                    nearest = apart;
                    along = s;
                }
            }
            crossings_.push_back(line.at(std::fmod(along + kCrossingAhead, line.length())));
        }
    }

    void build(City& city)
    {
        this->addCyclists();
        this->addWalkers();
        this->addCrossTraffic(city);
        this->addCrossingPeople(city);
        for (const Side& side : {kRight, kLeft}) {
            this->addParkedCars(side);
            this->addTrees(side);
            this->addHouses(RoadMap::routeRow(route_, side.front), side.front < 0.0 ? -1.0 : 1.0);
        }
        for (const Street& street : streets_) {
            for (const double left : {-1.0, 1.0}) {
                std::vector<Spot> ends;
                for (const double ahead : {-street.half, street.half}) {
                    ends.push_back(beside(street.middle, ahead, left * kStreetFront));
                }
                this->addHouses(Row(std::move(ends)), left);
            }
        }
        city.things = std::move(things_);
        city.terrain = Terrain(p_.ground, map_.area, [this](double x, double y) { return map_.zone(x, y) != RoadMap::ROAD && this->toStreet(x, y) > kStreetKerb; });
    }

  private:
    static constexpr size_t CROSSINGS = 8;

    struct Street
    {
        Spot   middle;
        double half;  // of its length [m]
    };

    /// The distance [m] of (x, y) from the middle of the nearest cross street.
    double toStreet(double x, double y) const
    {
        double nearest = 1e9;
        for (const Street& street : streets_) {
            nearest = std::min(nearest, std::abs(seenFrom(street.middle, x, y).second));
        }
        return nearest;
    }

    /// True when (x, y) is less than @p reach [m] from a crossing, along the road.
    bool atCrossing(double x, double y, double reach) const
    {
        return std::ranges::any_of(crossings_, [&](const Spot& crossing) {
            const auto [ahead, left] = seenFrom(crossing, x, y);
            return std::abs(ahead) < reach && std::abs(left) < 16.0;
        });
    }

    /// True when @p taken is true somewhere on the edge of a box.
    template <typename Taken>
    static bool edgeIs(const Spot& centre, double length, double width, Taken&& taken)
    {
        constexpr int STEPS = 24;
        for (int i = 0; i <= STEPS; ++i) {
            const double part = static_cast<double>(i) / STEPS - 0.5;
            for (const auto& [ahead, left] : {std::pair{part * length, width / 2.0}, {part * length, -width / 2.0}, {length / 2.0, part * width}, {-length / 2.0, part * width}}) {
                const Spot at = beside(centre, ahead, left);
                if (taken(at.x, at.y)) {
                    return true;
                }
            }
        }
        return false;
    }

    void addHouses(const Row& row, double outwards)
    {
        const auto in_a_street = [this](double x, double y) { return map_.zone(x, y) != RoadMap::OUTSIDE || this->toStreet(x, y) < kStreetFront - kMargin; };
        double     along = 0.0;
        while (along < row.length()) {
            const double height = dice_.uniform(6.0, 18.0);
            double       length = dice_.uniform(8.0, 20.0);
            for (; length >= 4.0; length /= 2.0) {
                const Spot centre = beside(row.at(along + length / 2.0), 0.0, outwards * kHouseDepth / 2.0);
                if (along + length <= row.length() && !edgeIs(centre, length, kHouseDepth, in_a_street)) {
                    things_.push_back({centre, length, kHouseDepth, height, Kind::FIXTURE});
                    break;
                }
            }
            along += length >= 4.0 ? length + (dice_.chance(0.15) ? dice_.uniform(2.0, 5.0) : 0.0) : 1.0;
        }
    }

    void addParkedCars(const Side& side)
    {
        const Row row = RoadMap::routeRow(route_, side.parked);
        for (double along = 0.0; along < row.length() - 6.0;) {
            const bool   van = dice_.chance(0.15);
            const double length = van ? 5.2 : dice_.uniform(4.0, 4.8);
            const double width = van ? 2.0 : dice_.uniform(1.75, 1.9);
            const double height = van ? 2.2 : dice_.uniform(1.4, 1.7);
            Spot         centre = row.at(along + length / 2.0);
            const double bend = std::remainder(row.at(along + length).heading - row.at(along).heading, kTurn);
            const bool   free = std::abs(bend) < 0.1 && !edgeIs(centre, length, width, [this](double x, double y) {
                return this->toStreet(x, y) < kStreetFront + 1.0 || this->atCrossing(x, y, 3.0);
            });
            const bool taken = dice_.chance(p_.parked);
            if (free && taken) {
                centre.heading += side.direction < 0 ? std::numbers::pi : 0.0;
                things_.push_back({centre, length, width, height, Kind::CAR});
            }
            along += length + dice_.uniform(0.9, 2.5);
        }
    }

    void addTrees(const Side& side)
    {
        const Row row = RoadMap::routeRow(route_, side.trees);
        for (double along = 0.0; along < row.length() - 3.0; along += dice_.uniform(7.0, 11.0)) {
            const Spot   spot = row.at(along);
            const double height = dice_.uniform(5.0, 7.0);
            const double what = dice_.uniform(0.0, 1.0);
            if (this->toStreet(spot.x, spot.y) < kStreetFront + 1.0 || this->atCrossing(spot.x, spot.y, 3.0)) {
                continue;
            }
            if (what < 0.6) {
                things_.push_back({spot, 2.4, 2.4, height, Kind::TREE});
            } else if (what < 0.85) {
                things_.push_back({spot, 0.15, 0.15, height, Kind::FIXTURE});  // a lamp post
            } else {
                things_.push_back({spot, 0.8, 0.4, 1.3, Kind::FIXTURE});       // a cabinet
            }
        }
    }

    Thing person(std::variant<Lane, Spot, Walk> path) { return {std::move(path), 0.5, 0.5, dice_.uniform(1.5, 1.9), Kind::PEDESTRIAN}; }

    void addWalkers()
    {
        // As many on each of the six lines as on the others, each in a stretch of its own. Four of ten on the first line of a side have company on the
        // second: two who walk side by side.
        const uint32_t stretches = (p_.pedestrians + 5) / 6;
        uint32_t       left = p_.pedestrians;
        for (uint32_t i = 0; i < stretches; ++i) {
            for (const Side& side : {kRight, kLeft}) {
                const auto phase = [&] { return (i + dice_.uniform(0.0, 0.9)) / stretches; };
                const auto add = [&](size_t line, double at) {
                    if (left > 0) {
                        --left;
                        things_.push_back(this->person(Lane{side.people[line], line == 2 ? -1 : 1, at, p_.period_laps, true}));
                    }
                };
                const double first = phase();
                const double second = phase();
                add(0, first);
                add(1, dice_.chance(0.4) ? first : second);
                add(2, phase());
            }
        }
    }

    void addCyclists()
    {
        for (uint32_t i = 0; i < p_.cyclists; ++i) {
            const Side&  side = i % 2 == 0 ? kRight : kLeft;
            const double phase = (i / 2 + dice_.uniform(0.1, 0.7)) / ((p_.cyclists + 1) / 2);
            // a round less than the traffic in a period, so the ego vehicle passes each of them
            const int rounds = std::max(1, p_.period_laps - 1);
            things_.push_back({Lane{side.cyclists, side.direction * rounds, phase, p_.period_laps, true}, 1.8, 0.6, 1.75, Kind::BICYCLE});
        }
    }

    /// True when @p thing passes nothing that moves, the ego vehicle included, from @p from_ns for @p duration_ns.
    bool clear(const Thing& thing, int64_t from_ns, int64_t duration_ns) const
    {
        for (int64_t t = from_ns; t <= from_ns + duration_ns; t += kLook) {
            const std::optional<Motion> at = Scene::motionOf(route_, thing, t);
            if (!at.has_value()) {
                continue;
            }
            const Box    box = boxOf(thing, *at);
            const Spot   place{at->x, at->y, at->heading};
            const bool   on_route = edgeIs(place, thing.length + 2.0, thing.width, [this](double x, double y) { return map_.zone(x, y) != RoadMap::OUTSIDE; });
            const Motion ego = route_.at(t);
            if (on_route && touch(box, {ego.x, ego.y, ego.heading, kEgo.length, kEgo.width, kEgo.top, 0}, kMargin)) {
                return false;
            }
            for (const Thing& other : things_) {
                // away from the road there are only the vehicles of the cross streets
                if (!other.moves() || (!on_route && !std::holds_alternative<Walk>(other.path))) {
                    continue;
                }
                const std::optional<Motion> there = Scene::motionOf(route_, other, t);
                if (there.has_value() && touch(box, boxOf(other, *there), kMargin)) {
                    return false;
                }
            }
        }
        return true;
    }

    /// The time nearest to @p wanted_ns, up to half a lap from it, at which the way of @p thing along @p walk is free.
    std::optional<int64_t> freeTime(Thing thing, Walk walk, int64_t wanted_ns) const
    {
        for (int64_t shift = 0; shift < route_.lapNs() / 2; shift = shift > 0 ? -shift : -shift + 1'000'000'000) {
            walk.leave_ns = ((wanted_ns + shift) % period_ns_ + period_ns_) % period_ns_;
            thing.path = walk;
            if (this->clear(thing, walk.leave_ns, walk.duration_ns)) {
                return walk.leave_ns;
            }
        }
        return std::nullopt;
    }

    void addCrossTraffic(City& city)
    {
        // The ego vehicle comes to the middle of a side four times a lap. Each of these comes out of the street there a few seconds before it.
        const int64_t passes = 4 * int64_t{p_.period_laps};
        for (uint32_t i = 0; i < p_.cross_traffic; ++i) {
            const int64_t pass = i * passes / p_.cross_traffic;
            const Street& street = streets_[static_cast<size_t>(pass % 2)];
            Spot          middle = street.middle;
            middle.heading += dice_.chance(0.5) ? 0.0 : std::numbers::pi;
            const Spot    from = beside(middle, -street.half, -kStreetLane);
            const Spot    to = beside(middle, street.half, -kStreetLane);
            const bool    truck = dice_.chance(0.2);
            Thing         thing{Spot{}, truck ? 7.0 : dice_.uniform(4.0, 4.8), truck ? 2.3 : 1.85, truck ? 3.0 : dice_.uniform(1.4, 1.7), truck ? Kind::TRUCK : Kind::CAR};
            const int64_t arrives = route_.lapNs() * (2 * pass + 1) / 8;
            const Motion  there = route_.at(arrives);
            const double  way = std::hypot(there.x - from.x, there.y - from.y) / kStreetSpeed + dice_.uniform(3.0, 9.0);  // [s]
            Walk          walk{from.x, from.y, to.x, to.y, period_ns_, 0, static_cast<int64_t>(2.0 * street.half / kStreetSpeed * 1e9), {}};
            const auto    leave = this->freeTime(thing, walk, arrives - static_cast<int64_t>(way * 1e9));
            walk.leave_ns = leave.value_or(0);
            thing.path = walk;
            this->addWhen(leave.has_value(), thing, city);
        }
    }

    void addCrossingPeople(City& city)
    {
        // from the trees of one side to those of the other
        const double way = kLeft.trees - kRight.trees;
        const auto   duration = static_cast<int64_t>(way / kWalkingSpeed * 1e9);
        for (size_t crossing = 0; crossing < CROSSINGS; ++crossing) {
            for (uint32_t i = 0; i < p_.crossing_people; ++i) {
                const double aside = kAside * (i - (p_.crossing_people - 1) / 2.0);
                const bool   from_right = dice_.chance(0.5);
                const Spot   right = beside(crossings_[crossing], aside, kRight.trees);
                const Spot   left = beside(crossings_[crossing], aside, kLeft.trees);
                const Spot&  from = from_right ? right : left;
                const Spot&  to = from_right ? left : right;
                Thing        thing = this->person(Spot{});
                const auto   lap = static_cast<int64_t>(dice_.uniform(0.0, p_.period_laps));

                // There in one lap and back half a period later, each at the free time nearest to the one at which it is in the middle of the road
                // when the ego vehicle stands before the crossing.
                const auto time = [&](int64_t in_lap, const Spot& a, const Spot& b) {
                    const int64_t stands = in_lap * route_.lapNs() + route_.lapNs() * (2 * static_cast<int64_t>(crossing) + 1) / (2 * static_cast<int64_t>(CROSSINGS));
                    return this->freeTime(thing, {a.x, a.y, b.x, b.y, period_ns_, 0, duration, {}}, stands - duration / 2);
                };
                const std::optional<int64_t> there = time(lap, from, to);
                const std::optional<int64_t> back = time((lap + p_.period_laps / 2) % p_.period_laps, to, from);
                const bool                   found = there.has_value() && back.has_value();
                if (found) {
                    thing.path = Walk{from.x, from.y, to.x, to.y, period_ns_, *there, duration, *back};
                }
                this->addWhen(found, thing, city);
            }
        }
    }

    void addWhen(bool found, const Thing& thing, City& city)
    {
        if (found) {
            things_.push_back(thing);
        } else {
            ++city.left_out;
        }
    }

    const Route&           route_;
    const City::Parameters p_;
    Dice                   dice_;
    RoadMap                map_;
    int64_t                period_ns_;
    std::vector<Thing>     things_;
    std::vector<Street>    streets_;
    std::vector<Spot>      crossings_;
};

}  // namespace

bool touch(const Box& a, const Box& b, double margin)
{
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double reach = (a.length + a.width + b.length + b.width) / 2.0 + 4.0 * margin;
    if (std::abs(dx) > reach || std::abs(dy) > reach) {
        return false;
    }
    for (const double heading : {a.heading, a.heading + std::numbers::pi / 2.0, b.heading, b.heading + std::numbers::pi / 2.0}) {
        const auto half = [&](const Box& box) {
            return std::abs(std::cos(box.heading - heading)) * (box.length / 2.0 + margin) + std::abs(std::sin(box.heading - heading)) * (box.width / 2.0 + margin);
        };
        if (std::abs(dx * std::cos(heading) + dy * std::sin(heading)) > half(a) + half(b)) {
            return false;
        }
    }
    return true;
}

City::City(const Route& route, const Parameters& parameters, std::vector<Thing> traffic, uint64_t seed)
{
    route.checkLane(kRight.front);
    route.checkLane(kLeft.front);
    if (parameters.period_laps < 1 || !(parameters.parked >= 0.0 && parameters.parked <= 1.0) || !(parameters.range > 0.0)) {
        throw std::invalid_argument("a city has a period of a lap or more, a part of 0 to 1 of parked cars, and a range");
    }
    Builder(route, parameters, std::move(traffic), seed).build(*this);
}

}  // namespace soak_simulator
