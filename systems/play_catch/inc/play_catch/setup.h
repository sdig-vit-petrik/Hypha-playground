#pragma once

/// @file
/// Setup: the values of config/world.toml.

#include "slung_load/rotors.h"

#include <array>
#include <optional>
#include <string>

namespace play_catch {

using slung_load::Rotors;
using slung_load::UavState;
using slung_load::Vec3;
using Vec2 = Eigen::Vector2d;

constexpr int kAircraft = 3, kStations = 4;

struct Setup
{
  /// What slung_load has for one aircraft; the values of its load and its cables are not used here. The x of its hook is towards the net (hookOf).
  slung_load::Vehicle aircraft{};
  double              aircraft_radius;

  struct Net
  {
    double side, mass, string;
    double pocket;  ///< how deep its middle hangs when the hem is tight
    int    edges;
    double drag_area;  ///< drag coefficient times the area of all its threads
    /// From the middle to a corner.
    double corner() const
    {
      return side / std::sqrt(3.0);
    }
  } net;

  struct Ball
  {
    double radius, mass, drag_area;
  } ball;

  double wake;  ///< the wash of an aircraft where it leaves the rotors: from its middle to where it has fallen to 1/e, m
  double wind;  ///< of a rally, at most, m/s

  Vec3 wait;  ///< the middle of the net

  struct Kid
  {
    Vec2                  at;
    double                hand_height, hand_off, reach, swing, chest_height, arms, speed_most;
    std::array<double, 2> flight, wait;
    Vec3 chest() const
    {
      return {at.x(), at.y(), chest_height};
    }
  } kid;

  std::array<Vec3, kStations> stations;
  double                      late;
  double                      range_noise, range_bias, position_time;
  double                      sight_noise, sight_bias, sight_late;  ///< of the cameras that see the other aircraft (heights.h), rad, rad, s

  /// A file with `like` is the one that it names but for the hook. @throws hypha::ConfigError for a file or a value that is missing or wrong.
  static Setup load(const std::string& path);

  /// Half the density times the area, over the mass: the ball loses that times the square of its speed.
  double ballDrag() const
  {
    return 0.5 * aircraft.air_density * ball.drag_area / ball.mass;
  }
  Vec3 ballAcceleration(const Vec3& velocity) const
  {
    return Vec3(0, 0, -aircraft.gravity) - this->ballDrag() * velocity.norm() * velocity;
  }
  /// The direction from the middle of the net to corner @p i, level. Aircraft 0 is the one farthest from the kid.
  static Vec3 cornerDirection(int i);
  /// Where on aircraft @p i the string is tied, from its centre of mass and in its own axes: all fly with the nose the same way.
  Vec3 hookOf(int i) const;
};

/// The file of the world of this node: `world_file` of its configuration, or in its place the one beside it that PLAY_CATCH_WORLD names, for all nodes alike.
std::string worldFile();

/// A ball in free flight.
struct Flight
{
  Vec3 position, velocity;

  /// Moves on by @p time.
  void fly(const Setup& setup, double time);
};

/// Where a ball that flies so comes down through a height, and after how long: x, y, s. Nothing if it does not get up there.
std::optional<Vec3> fall(const Setup& setup, const Flight& ball, double height);

/// By how much a ball that was seen so near the kid went too far, and too far to the left: it passed the chest, or will. Nothing if it did not fly there.
std::optional<Vec2> missOf(const Setup& setup, const Flight& ball);

}  // namespace play_catch
