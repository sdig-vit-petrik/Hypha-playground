#include "play_catch/heights.h"

#include <algorithm>
#include <cmath>

namespace play_catch {

namespace {

constexpr int    kSmooth = 25;     // pictures, over which it is smoothed: the fixes wander over seconds
constexpr double kMostUp = 1.2;    // rad: what is seen higher is not one of them
constexpr double kMostOff = 0.3;   // m

}  // namespace

void Heights::see(double time, const std::array<UavState, kAircraft>& aircraft, const Sights& sights)
{
  std::array<double, kAircraft> off{};
  const auto                    then = [&](int i) { return Vec3(aircraft[i].position - (time - sights.time) * aircraft[i].velocity); };
  for (int i = 0; i < kAircraft; ++i) {
    for (int j = 0; j < kAircraft; ++j) {
      if (i == j) {
        continue;
      }
      const Vec3   way = then(j) - then(i);
      const double up = sights.up[i][j], more = way.z() - std::tan(up) * way.head<2>().norm();  // j says that it is so much higher than it is seen
      if (!(std::abs(up) < kMostUp) || !(std::abs(more) < kMostOff)) {
        return;
      }
      off[j] += more / (2 * kAircraft);
      off[i] -= more / (2 * kAircraft);
    }
  }
  seen_ = std::min(seen_ + 1, kSmooth);
  for (int i = 0; i < kAircraft; ++i) {
    too_high_[i] += (off[i] - too_high_[i]) / seen_;
  }
}

}  // namespace play_catch
