#include "soak_simulator/world.h"

#include "soak_simulator/city.h"

#include <cmath>
#include <utility>
#include <vector>

HYPHA_LOG_MODULE_INIT("soak_world")

namespace soak_simulator {

namespace {

namespace constraints = hypha::constraints;
using hypha::config;

Route readRoute()
{
    const hypha::ConfigView table = config("route");
    Route::Parameters       p;
    p.lap_ns = std::llround(table.required<double>("lap_s", constraints::range(1.0, 86400.0)) * 1e9);
    p.center_x = table.required<double>("center_x", constraints::range(-1e5, 1e5));
    p.center_y = table.required<double>("center_y", constraints::range(-1e5, 1e5));
    for (const auto& [key, harmonics] : {std::pair{"x_cos", &p.x_cos}, {"x_sin", &p.x_sin}, {"y_cos", &p.y_cos}, {"y_sin", &p.y_sin}}) {
        *harmonics = table.required<std::vector<double>>(key, constraints::range(-1e5, 1e5));
    }
    p.speed_variation = table.required<double>("speed_variation");
    p.speed_waves = table.required<int>("speed_waves");
    return Route(std::move(p));
}

Kind kindOf(const std::string& name)
{
    for (const auto& [kind, text] : {std::pair{Kind::CAR, "car"}, {Kind::TRUCK, "truck"}, {Kind::BUS, "bus"}, {Kind::BICYCLE, "bicycle"}}) {
        if (name == text) {
            return kind;
        }
    }
    throw std::invalid_argument("a vehicle is a car, a truck, a bus or a bicycle, not a " + name);
}

/// The city that the table [city] asks for, or nothing when the file has none.
std::optional<City::Parameters> readCity(double range)
{
    const hypha::ConfigView  table = config("city");
    const std::optional<int> period = table.optional<int>("period_laps", constraints::range(1, 100));
    if (!period.has_value()) {
        return std::nullopt;
    }
    const auto       count = constraints::range(0, 1000);
    City::Parameters p{};
    p.ground.hill_height = table.required<double>("hill_height", constraints::range(0.0, 20.0));
    p.ground.hill_length = table.required<double>("hill_length", constraints::range(10.0, 10000.0));
    p.ground.kerb = table.required<double>("kerb", constraints::range(0.0, 0.5));
    p.range = range;
    p.period_laps = *period;
    p.parked = table.required<double>("parked", constraints::range(0.0, 1.0));
    p.pedestrians = table.required<uint32_t>("pedestrians", count);
    p.crossing_people = table.required<uint32_t>("crossing_people", constraints::range(0, 4));
    p.cyclists = table.required<uint32_t>("cyclists", count);
    p.cross_traffic = table.required<uint32_t>("cross_traffic", count);
    return p;
}

Scene readScene(uint32_t seed, double range)
{
    std::vector<Thing> things;
    const auto         read = [&things](const hypha::ConfigView& entry, const Lane& lane, Kind kind) {
        things.push_back({lane, entry.required<double>("length"), entry.required<double>("width"), entry.required<double>("height"), kind});
    };
    for (const hypha::ConfigView& entry : config().list("vehicles")) {
        read(entry,
             {entry.required<double>("offset"), entry.required<int>("laps", constraints::range(-10, 10)),
              entry.required<double>("phase", constraints::range(0.0, 1.0))},
             kindOf(entry.optional<std::string>("kind", "car")));
    }
    for (const hypha::ConfigView& entry : config().list("fixtures")) {
        read(entry, {entry.required<double>("offset"), 0, entry.required<double>("phase", constraints::range(0.0, 1.0))}, Kind::FIXTURE);
    }
    Route route = readRoute();
    if (const std::optional<City::Parameters> parameters = readCity(range)) {
        City city(route, *parameters, std::move(things), seed);
        if (city.left_out > 0) {
            HYPHA_LOG_WARN("{} who would cross the road found no time at which it is free: they are left out", city.left_out);
        }
        return Scene(std::move(route), std::move(city.things), std::move(city.terrain));
    }
    return Scene(std::move(route), std::move(things));
}

}  // namespace

World readWorld()
{
    const auto     frame = [](const char* key) { return config("frames").required<std::string>(key, constraints::nonempty()); };
    const uint32_t seed = config().required<uint32_t>("seed");
    const double   range = config().required<double>("range", constraints::range(1.0, 1000.0));
    Scene          scene = checked([&] { return readScene(seed, range); });
    const int64_t  round_ns = scene.route().lapNs() * config("city").optional<int>("period_laps", 1);
    return {std::move(scene), seed, range, round_ns, frame("map"), frame("base")};
}

Beat::Beat(int64_t period_ns, int64_t step_ns) : period_ns_(period_ns), step_ns_(step_ns)
{
    if (period_ns < step_ns) {
        throw hypha::ConfigError("soak_simulator: a sensor is due once a step at most, and a step takes " + std::to_string(step_ns / 1'000'000) + " ms");
    }
}

bool Beat::due(int64_t now_ns)
{
    const int64_t shifted = now_ns + step_ns_ / 2;
    const int64_t number = shifted / period_ns_ - (shifted % period_ns_ < 0 ? 1 : 0);
    return std::exchange(last_, number) != number;
}

int64_t periodOf(const hypha::ConfigView& table, const std::string& key)
{
    return std::llround(1e9 / table.required<double>(key, constraints::range(0.1, 1000.0)));
}

geometry_msgs::Quaternion quaternion(double x, double y, double z, double w)
{
    geometry_msgs::Quaternion q;
    q.x = x;
    q.y = y;
    q.z = z;
    q.w = w;
    return q;
}

geometry_msgs::Quaternion product(const geometry_msgs::Quaternion& a, const geometry_msgs::Quaternion& b)
{
    geometry_msgs::Quaternion q;
    q.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    q.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
    q.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
    q.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
    return q;
}

geometry_msgs::Quaternion attitudeOf(double yaw, double pitch, double roll)
{
    return product(product(quaternion(0.0, 0.0, std::sin(yaw / 2.0), std::cos(yaw / 2.0)), quaternion(0.0, std::sin(pitch / 2.0), 0.0, std::cos(pitch / 2.0))),
                   quaternion(std::sin(roll / 2.0), 0.0, 0.0, std::cos(roll / 2.0)));
}

geometry_msgs::TransformStamped mountOf(const std::string& base, const std::string& sensor, const std::array<double, 3>& position,
                                        const geometry_msgs::Quaternion& rotation)
{
    geometry_msgs::TransformStamped mount;
    mount.header.frame_id = base;
    mount.child_frame_id = sensor;
    mount.transform.translation.x = position[0];
    mount.transform.translation.y = position[1];
    mount.transform.translation.z = position[2];
    mount.transform.rotation = rotation;
    return mount;
}

}  // namespace soak_simulator
