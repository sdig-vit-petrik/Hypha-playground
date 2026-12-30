#pragma once

/// @file
/// Where a grand piano can be tied to. A strap round the body holds at its edge; a leg holds where it meets the body, and at its foot. In the piano's own frame, m.

#include "slung_load/vehicle.h"

#include <stdexcept>
#include <string>
#include <vector>

namespace slung_load::lab {

struct Place
{
  std::string name;
  Vec3        at;
};

inline const std::vector<Place>& places()
{
  static const std::vector<Place> all{
    {"key_right", {0.826, 0.851, 0.048}}, {"key_left", {0.826, -0.649, 0.048}},   {"curve", {0.176, 0.851, 0.048}},      {"bend", {-0.594, 0.256, 0.048}},
    {"tail", {-1.161, -0.232, 0.048}},    {"tail_left", {-0.794, -0.649, 0.048}}, {"side", {0.0, -0.649, 0.048}},        {"leg_right", {0.546, 0.741, -0.16}},
    {"leg_left", {0.546, -0.539, -0.16}}, {"leg_tail", {-0.834, -0.229, -0.16}},  {"foot_right", {0.546, 0.701, -0.77}}, {"foot_left", {0.546, -0.499, -0.77}},
    {"foot_tail", {-0.794, -0.229, -0.77}}};
  return all;
}

/// Ties the cables to four of them: "key_left+tail_left+foot_right+foot_tail".
inline void tie(Vehicle& vehicle, const std::string& names)
{
  size_t from = 0;
  for (Vec3& hook : vehicle.load_hooks) {
    const size_t      to = names.find('+', from);
    const std::string name = names.substr(from, to - from);
    bool              found = false;
    for (const Place& place : places()) {
      if (place.name == name) {
        hook = vehicle.load_lies.conjugate() * place.at, found = true;
      }
    }
    if (!found) {
      throw std::invalid_argument("a piano has no '" + name + "'");
    }
    from = to == std::string::npos ? names.size() : to + 1;
  }
}

}  // namespace slung_load::lab
