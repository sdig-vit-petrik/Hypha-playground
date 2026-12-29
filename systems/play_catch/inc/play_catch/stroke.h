#pragma once

/// @file
/// Stroke: one motion that catches the ball and throws it back, placed by where the ball comes down. The net goes through three poses: when the ball
/// comes, when it has been stopped with the net drawn close, and when the aircraft fly apart and the net throws; then it brakes. How it is
/// aimed while the ball is in the net is somebody else's (guide.h).

#include "play_catch/course.h"

#include <array>
#include <functional>
#include <string>

namespace play_catch {

class Stroke
{
public:
  struct Value
  {
    const char* name;
    double      spread;  ///< with which a search begins
  };
  /// Along the ground towards the kid (x) and up (z) from where the ball is met; radii in parts of the taut one; SI units.
  static constexpr std::array kValues{
    Value{"come_x", 0.05},   Value{"come_z", 0.05},   Value{"come_vx", 0.4},    Value{"come_vz", 0.3},     Value{"come_lean", 0.1},
    Value{"come_radius", 0.03}, Value{"turn_s", 0.04}, Value{"turn_x", 0.1},    Value{"turn_z", 0.08},     Value{"turn_vx", 0.6},
    Value{"turn_vz", 0.4},   Value{"turn_lean", 0.12}, Value{"turn_radius", 0.08}, Value{"throw_s", 0.05}, Value{"throw_x", 0.1},
    Value{"throw_z", 0.08},  Value{"throw_vx", 0.4},  Value{"throw_vz", 0.4},   Value{"throw_ax", 3.0},    Value{"throw_az", 3.0},
    Value{"throw_lean", 0.1}, Value{"throw_lean_rate", 0.5}, Value{"throw_radius", 0.06}, Value{"throw_radius_rate", 0.5}, Value{"farther", 0.2},
    Value{"stop_s", 0.12},   Value{"stop_lean", 0.1}, Value{"stop_radius", 0.03}};
  static constexpr double kSooner = 0.4;  ///< of the way that a change of the velocity at the end of a leg would make in it, that end is moved
  static constexpr size_t kCount = kValues.size();
  using Values = std::array<double, kCount>;

  /// [stroke] of a file. @throws hypha::ConfigError
  static Values load(const std::string& path);

  Stroke(const Setup& setup, const Values& values) : setup_(setup), v_(values), taut_(tautRadius(setup)) {}

  /// How much otherwise than ever the net throws, towards the kid and to the left of that.
  struct Push
  {
    Vec2 velocity{Vec2::Zero()};  ///< m/s
    Vec2 place{Vec2::Zero()};     ///< m: where it then is
    bool operator==(const Push&) const = default;
  };

  /// The whole of it from @p now on, for a ball that is met at @p place at the time @p meets. It brakes in @p brake of the time of the file.
  Course from(double time, const Motion& now, double meets, const Vec2& place, const Push& push, double brake = 1.0) const;
  /// The same before the ball has come. How fast the net goes with the ball when it comes is as in the file, or less if an aircraft would have to tilt
  /// its rotors into its own string for it.
  Course towards(double time, const Motion& now, double meets, const Vec2& place, double brake = 1.0) const;

  /// s after the meeting: when it has thrown and begins to brake.
  double throws() const
  {
    return v_[6] + v_[13];
  }

private:
  Course from(double time, const Motion& now, double meets, const Vec2& place, const Push& push, double brake, double along) const;
  /// The least angle from a string up to the rotors of its aircraft on that course until @p end, rad, less what makes them touch.
  double room(const Course& course, double end) const;

  Setup  setup_;
  Values v_;
  double taut_;
};

}  // namespace play_catch
