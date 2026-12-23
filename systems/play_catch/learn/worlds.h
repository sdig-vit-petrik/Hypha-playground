#pragma once

/// @file
/// anotherWorld: a world that is not the one of config/world.toml, but might be the real one. What flies is not told.

#include "play_catch/setup.h"

#include "slung_load/random.h"

#include <cmath>

namespace play_catch {

constexpr size_t kGuesses = 13;

/// The values of a world that nobody has measured.
inline std::array<double*, kGuesses> guesses(Setup& world)
{
  return {&world.ball.mass, &world.ball.drag_area, &world.net.mass, &world.net.drag_area, &world.net.pocket, &world.net.string, &world.wake,
          &world.wind, &world.aircraft.rotor_max, &world.aircraft.rotor_lag, &world.aircraft.uav_area, &world.range_noise, &world.range_bias};
}
/// So far off may each be, as a part.
constexpr std::array<double, kGuesses> kOff{0.3, 0.5, 0.3, 0.5, 0.15, 0.05, 0.3, 1.0, 0.1, 0.5, 0.5, 0.5, 0.5};

/// Each guess of @p file times a factor that is drawn anew for each @p seed. At @p strength 1 it lies between 1 / (1 + off) and 1 + off, as often
/// below one as above it; at 0 the world is that of the file.
inline Setup anotherWorld(const Setup& file, unsigned seed, double strength = 1.0)
{
  slung_load::Random random(seed + 2000000);
  Setup              world = file;
  const auto         values = guesses(world);
  for (size_t k = 0; k < kGuesses; ++k) {
    *values[k] *= std::exp(random.uniform(-1, 1) * strength * std::log1p(kOff[k]));
  }
  return world;
}

/// How far each guess of @p file is off in @p world: -1 to 1.
inline std::array<double, kGuesses> howFarOff(Setup file, Setup world)
{
  std::array<double, kGuesses> off{};
  const auto                   guessed = guesses(file), is = guesses(world);
  for (size_t k = 0; k < kGuesses; ++k) {
    off[k] = *guessed[k] > 0 ? std::log(*is[k] / *guessed[k]) / std::log1p(kOff[k]) : 0.0;
  }
  return off;
}

}  // namespace play_catch
