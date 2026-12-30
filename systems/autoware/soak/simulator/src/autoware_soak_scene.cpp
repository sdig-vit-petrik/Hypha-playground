/// The autoware_soak_scene tool, for render/render.py: prints one round of the city as JSON, as the cameras of the parameter file see it. One
/// argument, the parameter file of soak_cameras. Lengths are in metres, angles in radians, and places are in the map.
#include <hypha/config_file.h>

#include "soak_simulator/city.h"
#include "soak_simulator/pictures.h"

#include <cstdio>
#include <exception>
#include <format>
#include <optional>
#include <string>
#include <utility>
#include <variant>

namespace {

using namespace soak_simulator;

template <typename... Args>
void put(std::format_string<Args...> format, Args&&... args)
{
    std::fputs(std::format(format, std::forward<Args>(args)...).c_str(), stdout);
}

const char* nameOf(Kind kind)
{
    switch (kind) {
        case Kind::FIXTURE: return "fixture";
        case Kind::TREE: return "tree";
        case Kind::CAR: return "car";
        case Kind::TRUCK: return "truck";
        case Kind::BUS: return "bus";
        case Kind::BICYCLE: return "bicycle";
        case Kind::PEDESTRIAN: return "person";
    }
    return "";
}

void print(const World& world, const CameraSet& cameras)
{
    const Scene&               scene = world.scene;
    const Terrain::Parameters& ground = scene.terrain().parameters();
    const int64_t              beats = Pictures::beatsOf(world, cameras);
    put("{{\"id\": \"{:016x}\", \"jpeg_quality\": {}, \"hills\": {{\"height\": {}, \"length\": {}, \"kerb\": {}}}, \"kerbs\": [{}, {}], "
        "\"street\": {{\"kerb\": {}, \"lane\": {}}},\n\"cameras\": [", sceneId(world, cameras),
               cameras.jpeg_quality, ground.hill_height, ground.hill_length, ground.kerb, City::KERB_RIGHT, City::KERB_LEFT, City::STREET_KERB, City::STREET_LANE);
    const char* comma = "";
    for (const auto& [name, frame, p] : cameras.entries) {
        put("{}{{\"name\": \"{}\", \"at\": [{}, {}, {}], \"yaw\": {}, \"width\": {}, \"height\": {}, \"focal\": {}, \"k1\": {}, \"k2\": {}}}", std::exchange(comma, ",\n"), name,
                   p.x, p.y, p.z, p.yaw, p.width, p.height, p.focal, p.k1, p.k2);
    }
    // the middle of the road, in steps of about half a metre: x, y, heading
    put("],\n\"road\": [");
    comma = "";
    constexpr int PLACES = 1300;
    for (int i = 0; i < PLACES; ++i) {
        const Motion at = scene.route().at(0, {0.0, 0, static_cast<double>(i) / PLACES, 1, true});
        put("{}[{:.3f}, {:.3f}, {:.5f}]", std::exchange(comma, ", "), at.x, at.y, at.heading);
    }
    // "at" is where a thing stands, x, y, z and heading, and "way" is from where to where one walks or drives across the road
    put("],\n\"things\": [");
    comma = "";
    for (size_t i = 0; i < scene.things().size(); ++i) {
        const Thing& thing = scene.things()[i];
        put("{}{{\"kind\": \"{}\", \"length\": {:.3f}, \"width\": {:.3f}, \"height\": {:.3f}", std::exchange(comma, ",\n"), nameOf(thing.kind), thing.length, thing.width, thing.height);
        if (const Walk* way = std::get_if<Walk>(&thing.path)) {
            put(", \"way\": [{:.3f}, {:.3f}, {:.3f}, {:.3f}]", way->from_x, way->from_y, way->to_x, way->to_y);
        }
        if (const std::optional<Motion> at = scene.motion(i, 0); !thing.moves() && at.has_value()) {
            put(", \"at\": [{:.3f}, {:.3f}, {:.3f}, {:.5f}]", at->x, at->y, scene.terrain().height(at->x, at->y), at->heading);
        }
        put("}}");
    }
    // of each beat: the time, the vehicle (x, y, z, heading, pitch, roll) and what moves (index, x, y, z, heading, speed)
    put("],\n\"beats\": [");
    comma = "";
    for (int64_t beat = 0; beat < beats; ++beat) {
        const int64_t  time = beat * cameras.period_ns - cameras.delay_ns;
        const Motion   ego = scene.ego(time);
        const Attitude stands = scene.terrain().attitude(ego);
        put("{}{{\"time\": {:.3f}, \"ego\": [{:.4f}, {:.4f}, {:.4f}, {:.6f}, {:.6f}, {:.6f}], \"moving\": [", std::exchange(comma, ",\n"), static_cast<double>(time) * 1e-9, ego.x, ego.y,
                   stands.z, ego.heading, stands.pitch, stands.roll);
        const char* inner = "";
        for (size_t i = 0; i < scene.things().size(); ++i) {
            if (const std::optional<Motion> at = scene.motion(i, time); scene.things()[i].moves() && at.has_value()) {
                put("{}[{}, {:.3f}, {:.3f}, {:.3f}, {:.5f}, {:.3f}]", std::exchange(inner, ", "), i, at->x, at->y, scene.terrain().height(at->x, at->y), at->heading, at->speed);
            }
        }
        put("]}}");
    }
    put("]}}\n");
}

}  // namespace

int main(int argc, char** argv)
{
    if (argc != 2) {
        std::fputs("usage: autoware_soak_scene <the parameter file of soak_cameras>\n", stderr);
        return 2;
    }
    try {
        const hypha::ConfigContext context(argv[1]);
        const World                world = readWorld();
        if (world.scene.terrain().flat()) {
            throw hypha::ConfigError("the renderer knows the city alone, and this scene has none");
        }
        print(world, readCameraSet(world));
    } catch (const std::exception& error) {
        std::fprintf(stderr, "autoware_soak_scene: %s\n", error.what());
        return 1;
    }
    return std::fflush(stdout) == 0 ? 0 : 1;
}
