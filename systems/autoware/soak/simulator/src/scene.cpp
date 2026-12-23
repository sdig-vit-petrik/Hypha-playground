#include "soak_simulator/scene.h"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace soak_simulator {

Scene::Scene(Route route, std::vector<Thing> things) : route_(std::move(route)), things_(std::move(things))
{
    for (const Thing& thing : things_) {
        if (!(thing.length > 0.0 && thing.width > 0.0 && thing.height > 0.0)) {
            throw std::invalid_argument("a vehicle or a fixture has a length, a width and a height");
        }
        route_.checkLane(thing.lane.offset);
    }
}

void Scene::boxes(int64_t elapsed_ns, std::vector<Box>& boxes) const
{
    const Motion ego = this->ego(elapsed_ns);
    const double cosine = std::cos(ego.heading);
    const double sine = std::sin(ego.heading);
    boxes.clear();
    for (size_t i = 0; i < things_.size(); ++i) {
        const Motion at = this->motion(i, elapsed_ns);
        const double x = at.x - ego.x;
        const double y = at.y - ego.y;
        boxes.push_back({cosine * x + sine * y, cosine * y - sine * x, at.heading - ego.heading, things_[i].length, things_[i].width,
                         things_[i].height, things_[i].vehicle ? VEHICLE_INTENSITY : FIXTURE_INTENSITY});
    }
}

}  // namespace soak_simulator
