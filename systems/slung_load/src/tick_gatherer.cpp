#include "slung_load/tick_gatherer.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace slung_load {

namespace {

constexpr double kSame = 1e-6;    // s, between samples of one time
constexpr double kAgain = 1.0;    // s: so much earlier than the last tick, the clock has started again

bool complete(const Tick& tick)
{
  return tick.load && std::ranges::all_of(tick.aircraft, [](const Tick::FromAircraft& a) { return a.imu && a.rotor_speeds && a.cell; });
}

}  // namespace

Tick* TickGatherer::at(double time)
{
  if (!std::isfinite(time)) {
    return nullptr;
  }
  if (time < given_ - kAgain) {
    *this = {};
  }
  if (time < given_ + kSame) {
    return nullptr;
  }
  auto place = std::ranges::find_if(ticks_, [&](const Tick& tick) { return tick.time > time - kSame; });
  if (place == ticks_.end() || place->time > time + kSame) {
    place = ticks_.insert(place, Tick{});
    place->time = time;
  }
  return &*place;
}

std::optional<Tick> TickGatherer::next(double now)
{
  if (ticks_.empty() || !(complete(ticks_.front()) || now > ticks_.front().time + kWait - kSame)) {
    return std::nullopt;
  }
  Tick tick = std::move(ticks_.front());
  ticks_.pop_front();
  given_ = tick.time;
  return tick;
}

}  // namespace slung_load
