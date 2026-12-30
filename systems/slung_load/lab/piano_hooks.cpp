// Where to tie four cables to a grand piano: every four of the places that it offers, held flat and on its side in a corridor.
//   piano_hooks WIDTH STARTS PART PARTS      every PARTS-th set from PART on, one CSV line for each that is held everywhere: first the least room to spare, then
//   for on its side, half way, flat, and compact on its side (-900: not found) the room to spare and the sway of the piano and of the aircraft at 0.5 m/s, cm
#include "piano_places.h"

#include "slung_load/holding.h"
#include "slung_load/hover_gain.h"
#include "slung_load/plant.h"

#include <algorithm>
#include <cstdio>
#include <string>

using namespace slung_load;
using namespace slung_load::whole;

int main(int argc, char** argv)
{
  const double    width = argc > 1 ? std::atof(argv[1]) : 1.3;
  const int       starts = argc > 2 ? std::atoi(argv[2]) : 9, part = argc > 3 ? std::atoi(argv[3]) : 0, parts = argc > 4 ? std::atoi(argv[4]) : 1;
  const Vehicle   vehicle = Vehicle::load(GRAND_FILE);
  const LoadShape shape = LoadShape::load(GRAND_FILE);
  const auto& places = lab::places();
  std::vector<std::array<int, 4>> sets;
  const int                       n = static_cast<int>(places.size());
  for (int a = 0; a < n; ++a) for (int b = a + 1; b < n; ++b) for (int c = b + 1; c < n; ++c) for (int d = c + 1; d < n; ++d) sets.push_back({a, b, c, d});
  {
    for (size_t k = part; k < sets.size(); k += parts) {
      Vehicle v = vehicle;
      for (int i = 0; i < 4; ++i) {
        v.load_hooks[i] = v.load_lies.conjugate() * places[sets[k][i]].at;
      }
      const RoomAirConfig config{.shape = shape, .draft = 0.5};
      const RoomAir       still(v, {.shape = shape});
      const RestingAir    air = [&](const World& x) {
        const auto moving = [](const Body& b) { return Moving{b.p, b.v, b.q, b.w}; };
        AirScene   scene;
        scene.load = moving(x.load);
        for (int i = 0; i < 4; ++i) scene.uav[i] = moving(x.uav[i]), scene.thrust[i] = x.push[i].thrust;
        return still.onLoad(scene);
      };
      for (const double side : {90.0, -90.0}) {  // which of its long sides is up: the curved one, or the straight
      std::string text = side > 0 ? "curved_up," : "straight_up,";
      for (int i = 0; i < 4; ++i) text += (i ? "+" : "") + places[sets[k][i]].name;
      double worst = 1e9;
      HoldAsk quick{.attitude = Eigen::AngleAxisd(side * M_PI / 180, Vec3::UnitX()) * v.load_lies, .shape = shape, .room = Room::passage(width)};
      quick.position.y() = -shape.reach(quick.attitude, Vec3::UnitY()).mean();
      if (holds(v, quick, 12, 1).empty()) continue;  // without jets already
      struct Pose { double roll, wide, reach; bool must; };
      for (const auto& [roll, wide, reach, must] : {Pose{side, width, 0.0, true}, {side / 2, 0.0, 0.0, true}, {0.0, 0.0, 0.0, true}, {side, width, 1.5 + v.span() / 2, false}}) {
        HoldAsk ask{.attitude = Eigen::AngleAxisd(roll * M_PI / 180, Vec3::UnitX()) * v.load_lies, .shape = shape, .reach = reach, .air = air};
        const Eigen::Vector2d body = shape.reach(ask.attitude, Vec3::UnitY());
        ask.position = Vec3(0, wide > 0 ? -body.mean() : 0.0, 3);
        double best = -9, corner = 0, uav = 0;
        for (const double margin : wide > 0 ? std::vector{0.0, 0.1} : std::vector{0.0}) {
          if (wide > 0) ask.room = Room::passage(wide), ask.keep = margin;
          for (const Hold& hold : holds(v, ask, starts, 1)) {
            try {
              Weights weights;
              weights.load_p = weights.gentle;
              const HoverGain gain = hoverGain(slopes(Model(v), hold.knot, {.force = hold.air.force}), weights);
              const Sway      sway = expectedSway(v, hold, gain.x, gain.d, config, 1.0, 0.39);
              const double    half = wide > 0 ? wide / 2 : 1.0;
              double          spare = half - (wide > 0 ? (body[1] - body[0]) / 2 : 0.0) - 4 * sway.corner;
              for (int i = 0; i < 4; ++i) spare = std::min(spare, half - v.span() / 2 - (wide > 0 ? std::abs(hold.knot.x.uav[i].p.y()) : 0.0) - 4 * sway.aircraft[i]);
              if (spare > best) best = spare, corner = sway.corner, uav = *std::ranges::max_element(sway.aircraft);
            } catch (const std::runtime_error&) {
            }
          }
        }
        char line[160];
        std::snprintf(line, sizeof line, ",%.0f,%.1f,%.1f", 100 * best, 100 * corner, 100 * uav);
        text += line;
        if (must) worst = std::min(worst, best);
        if (worst < -1) break;
      }
      if (worst < -1) continue;  // not held somewhere
      std::printf("%.0f,%s\n", 100 * worst, text.c_str());
      std::fflush(stdout);
      }
    }
  }
}
