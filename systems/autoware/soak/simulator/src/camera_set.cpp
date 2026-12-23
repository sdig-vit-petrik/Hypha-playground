#include "soak_simulator/camera_set.h"

#include "soak_simulator/noise.h"

#include <array>
#include <cmath>
#include <initializer_list>
#include <numbers>
#include <optional>

namespace soak_simulator {

namespace {

namespace constraints = hypha::constraints;
using hypha::config;

constexpr double kDegree = std::numbers::pi / 180.0;

}  // namespace

CameraSet readCameraSet(const World& world)
{
    const hypha::ConfigView shared = config("camera");
    CameraSet               set{};
    set.period_ns = periodOf(shared, "rate_hz");
    set.delay_ns = int64_t{shared.required<uint32_t>("delay_ms", constraints::range(0, 10000))} * 1'000'000;
    set.jpeg_quality = shared.required<int>("jpeg_quality", constraints::range(1, 100));
    Camera::Parameters p{};
    p.width = shared.required<int>("width");
    p.height = shared.required<int>("height");
    p.focal = shared.required<double>("focal");
    p.k1 = shared.required<double>("k1");
    p.k2 = shared.required<double>("k2");
    p.range = world.range;
    for (const hypha::ConfigView& entry : config().list("cameras")) {
        const auto position = entry.required<std::array<double, 3>>("position", constraints::range(-100.0, 100.0));
        p.x = position[0];
        p.y = position[1];
        p.z = position[2];
        p.yaw = entry.required<double>("yaw_deg", constraints::range(-180.0, 180.0)) * kDegree;
        set.entries.push_back({entry.required<std::string>("name", constraints::nonempty()), entry.required<std::string>("frame", constraints::nonempty()), p});
    }
    if (set.entries.empty()) {
        throw hypha::ConfigError("soak_cameras: no [[cameras]]");
    }
    return set;
}

uint64_t sceneId(const World& world, const CameraSet& cameras)
{
    uint64_t   id = 0;
    const auto add = [&id](std::initializer_list<double> values) {
        for (const double value : values) {
            id = mix(id ^ static_cast<uint64_t>(std::llround(value * 100.0)));
        }
    };
    const auto milliseconds = [](int64_t ns) { return static_cast<double>(ns / 1'000'000); };
    add({milliseconds(world.round_ns), milliseconds(cameras.period_ns), milliseconds(cameras.delay_ns)});
    for (const CameraSet::Entry& entry : cameras.entries) {
        const Camera::Parameters& p = entry.camera;
        add({p.x, p.y, p.z, p.yaw / kDegree, static_cast<double>(p.width), static_cast<double>(p.height), p.focal, p.k1 * 100.0, p.k2 * 100.0});
    }
    // where all is at the beginning and at another time of the round, which tells the ways apart
    for (const int64_t time : {int64_t{0}, world.round_ns / 7}) {
        const Motion ego = world.scene.ego(time);
        add({ego.x, ego.y, world.scene.terrain().attitude(ego).z});
        for (size_t i = 0; i < world.scene.things().size(); ++i) {
            const Thing& thing = world.scene.things()[i];
            add({static_cast<double>(thing.kind), thing.length, thing.width, thing.height});
            if (const std::optional<Motion> at = world.scene.motion(i, time)) {
                add({at->x, at->y});
            }
        }
    }
    return id;
}

}  // namespace soak_simulator
