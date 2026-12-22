#pragma once

/// @file
/// The state and the input of the formation as the model has them (tools/slung_load/model.py): the load on four taut cables.
/// Where each part is, once. World frame, SI units; s points from the aircraft's hook to the load's.

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace slung_load {

using Vec3 = Eigen::Vector3d;

inline constexpr int kUavs = 4;
inline constexpr int kStates = 53;
inline constexpr int kInputs = 16;

using State = Eigen::Matrix<double, kStates, 1>;
using Input = Eigen::Matrix<double, kInputs, 1>;

/// The first entry of each part of the state.
namespace at {
inline constexpr int position = 0, attitude = 3, velocity = 7, body_rate = 10;  // attitude: w, x, y, z
constexpr int cable(int i) { return 13 + 10 * i; }
constexpr int cable_rate(int i) { return 16 + 10 * i; }
constexpr int cable_acceleration(int i) { return 19 + 10 * i; }
constexpr int tension(int i) { return 22 + 10 * i; }
}  // namespace at

inline Vec3 part(const State& x, int first)
{
  return x.segment<3>(first);
}

inline Eigen::Quaterniond attitude(const State& x)
{
  return {x[at::attitude], x[at::attitude + 1], x[at::attitude + 2], x[at::attitude + 3]};
}

/// Brings the attitude and the directions of the cables back to length one.
void normalize(State& x);

}  // namespace slung_load
