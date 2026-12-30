#pragma once

/// @file
/// The whole system as it is: the load, four cables that stretch, and four aircraft as rigid bodies whose rotors lag. What a flight
/// has that no file knows is `Unknown`, and enters the model like a state, so that a gain can be made for it as well.
///
/// The heading of an aircraft is left out: its errors are written in the frame that the reference carries along without turning about its own z.

#include "slung_load/error_state.h"
#include "slung_load/rotors.h"
#include "slung_load/state.h"
#include "slung_load/vehicle.h"

#include <array>

namespace slung_load::whole {

struct Body
{
  Vec3               p{Vec3::Zero()}, v{Vec3::Zero()};
  Eigen::Quaterniond q{Eigen::Quaterniond::Identity()};
  Vec3               w{Vec3::Zero()};  ///< body
};

struct Pushing  ///< of the rotors of one aircraft, in its frame
{
  double thrust{0};
  Vec3   torque{Vec3::Zero()};
};

struct World
{
  Body                   load;
  std::array<Body, 4>    uav;
  std::array<Pushing, 4> push;
};

/// What no file knows. Constants, or slow.
struct Unknown
{
  double                mass{0};                 ///< of the load, over that of the file, as a part of it
  Vec3                  wind{Vec3::Zero()};
  Vec3                  force{Vec3::Zero()};     ///< on the load, that nothing else explains, N
  double                soft{0};                 ///< 1 / stiffness less 1 / kStiffness, m/N
  std::array<double, 4> longer{};                ///< of each cable, m
  std::array<Vec3, 4>   shove{Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};  ///< on each aircraft, that nothing else explains, N, world:
                                                                                            ///< most of it is a thrust that points not quite where its estimator says
};

inline constexpr double kStiffness = 720.0;  ///< N/m, in the middle of what a cable may have (by its inverse)

inline constexpr int kLoad = 12, kUav = 13, kX = kLoad + 4 * kUav, kP = 24, kU = 16 - 4;  // u: thrust and the torque about x and y
using Error = Eigen::Matrix<double, kX, 1>;
using Commands = Eigen::Matrix<double, kU, 1>;
using Params = Eigen::Matrix<double, kP, 1>;
constexpr int uavAt(int i) { return kLoad + kUav * i; }

Params vectorOf(const Unknown& d);
Unknown unknownOf(const Params& v);

struct Pull
{
  Vec3   direction;  ///< from the aircraft's hook to the load's
  double tension, length;
};

/// What is left of the formation.
struct Left
{
  int  without{-1};   ///< the aircraft that carries nothing any more, or -1
  bool hangs{false};  ///< its rotors have stopped, and it hangs on its cable below the load; else the cable is cut and it flies
  double part{0};     ///< by how much its cable still holds: only for the way from four to three, before the flight
};

class Model
{
public:
  explicit Model(const Vehicle& vehicle, const Left& left = {}) : vehicle_(vehicle), left_(left) {}
  const Vehicle& vehicle() const { return vehicle_; }
  const Left&    left() const { return left_; }
  bool           holds(int i) const { return i != left_.without; }

  Pull pull(const Body& load, const Body& uav, int i, const Unknown& d, bool slack = true) const;

  struct Rate
  {
    Vec3 p, v, w, turn;  ///< turn: body rate
  };
  struct Rates
  {
    Rate                   load;
    std::array<Rate, 4>    uav;
    std::array<Pushing, 4> push;
  };

  /// @p command: thrust and torque about x and y of each aircraft.
  Rates rates(const World& x, const Commands& command, const Unknown& d, bool slack = true) const;

  static World along(const World& x, const Rates& r, double dt);

  /// The midpoint rule: at 1 to 2.5 ms good to a micrometre for these cables.
  World step(const World& x, const Commands& u, const Unknown& d, double dt, int count = 1, bool slack = true) const;

private:
  Vehicle vehicle_;
  Left    left_;
};

/// The turn of an aircraft about its own z against the reference, and the rest of the difference, as a vector without z.
struct Tilt
{
  Eigen::Quaterniond heading;
  Vec3               off;
};
Tilt tiltOf(const Eigen::Quaterniond& q, const Eigen::Quaterniond& reference);

Error errorOf(const World& x, const World& r);

World moved(const World& r, const Error& e);

}  // namespace slung_load::whole
