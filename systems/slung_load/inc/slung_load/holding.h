#pragma once

/// @file
/// Holding: where four aircraft have to be, so that a large load rests in a given attitude, with every cable taut and clear of it, and all of them between two walls. The pulls that
/// carry a load are not one but a family of six numbers; what is sought is one of them that breaks no condition.

#include "slung_load/air.h"
#include "slung_load/room.h"
#include "slung_load/whole_reference.h"

#include <functional>
#include <optional>
#include <vector>

namespace slung_load::whole {

/// What the air does to the load while everything is at rest.
using RestingAir = std::function<Push(const World&)>;

struct HoldAsk
{
  Eigen::Quaterniond attitude{Eigen::Quaterniond::Identity()};
  Vec3               position{Vec3::Zero()};
  LoadShape          shape{};
  std::optional<Room> room{};                 ///< that aircraft and cables stay in; none: a hall. Whether the load itself fits is for whoever asks
  double             keep{0.0};                ///< m, that a tip of a rotor stays from its walls
  double             reach{0.0};               ///< m, that a tip of a rotor may be from the load along x at most; 0: as far as it likes
  RestingAir         air{};                    ///< none: still
};

struct HoldLimits
{
  double tension_min{4.0}, tension_max{60.0};  ///< N
  double thrust_max{85.0};                     ///< N, of an aircraft: 15 less than it has
  double above{0.26};                          ///< sine of the least angle of a cable above the horizontal
  double apart{0.10};                          ///< m, between the rotors of two aircraft, seen from above too: nobody flies in another one's jet
  double cables{0.12};                         ///< m, between two cables
  double clear{0.02}, clear_most{0.05};        ///< m, of a cable from the load near its hook, and farther out
};

struct Hold
{
  Knot                       knot;
  Eigen::Matrix<double, 3, 4> pulls;  ///< N, on the load, world
  Push                       air;     ///< on the load
};

/// The world at rest with these pulls on the load.
Knot restingWith(const Vehicle& vehicle, const Vec3& position, const Eigen::Quaterniond& attitude, const Eigen::Matrix<double, 3, 4>& pulls);

/// At rest with the pulls nearest to these that carry the load, in the air that is there then. Whether anything is broken it does not ask.
Hold restingNear(const Vehicle& vehicle, const HoldAsk& ask, const Eigen::Matrix<double, 3, 4>& pulls);

/// Near to @p from, as when a formation follows a load that turns a little; nothing if no condition-keeping one is found.
std::optional<Hold> holdNear(const Vehicle& vehicle, const HoldAsk& ask, const Eigen::Matrix<double, 3, 4>& from, const HoldLimits& limits = {});

/// Those that are found from @p starts random beginnings, each kind once. Not finding one does not prove that there is none.
std::vector<Hold> holds(const Vehicle& vehicle, const HoldAsk& ask, int starts, unsigned seed, const HoldLimits& limits = {});

/// How far a load and the aircraft stray in a draft, as a linear model has it.
struct Sway
{
  double                corner;    ///< m, RMS along y, of the corner of the load that strays most
  std::array<double, 4> aircraft;  ///< m, RMS along y
  double                corner_any;    ///< the same in the direction of the plane in which each strays most
  std::array<double, 4> aircraft_any;
  Eigen::Matrix<double, kX, kX> spread;  ///< covariance of all errors
};
/// @p draft and @p config: as of a RoomAir. The gain knows the forces 0.3 s late.
Sway expectedSway(const Vehicle& vehicle, const Hold& hold, const Eigen::Matrix<double, kU, kX>& gain, const Eigen::Matrix<double, kU, kP>& feed,
                  const RoomAirConfig& config, double rotor_drag, double inflow);

/// What the sensors leave open beside the wind: deviations of each axis, as they were on the bench without any (JointFilter, harsh world, the piano on its side).
struct SensorSway
{
  double load{0.008}, load_turn{0.018};      ///< m, rad
  double aircraft{0.02}, aircraft_tilt{0.009};
};

/// How safe a formation is: of everything that can go wrong, how many of its own deviations there are until it does, and the least of these counts. At 3 one is left
/// about once in a thousand looks, at 4 hardly ever; below 2 it is a matter of seconds.
struct Safety
{
  double      index;
  const char* what;  ///< that comes first: "piano to wall", "aircraft to wall", and so on
};
/// @p room: none for a hall
Safety safetyOf(const Vehicle& vehicle, const Hold& hold, const LoadShape& shape, const std::optional<Room>& room, const Sway& sway, const SensorSway& sensors = {});

/// What a formation is worth: its sway is worked out anew wherever it is asked for.
using SwayOf = std::function<Sway(const Hold&)>;  ///< may throw std::runtime_error for one that nothing holds

struct Held
{
  Hold   hold;
  Safety safety;
};
/// The formation as it is, and how safe; nothing if nothing holds it.
std::optional<Held> judged(const Vehicle& vehicle, const HoldAsk& ask, const Hold& hold, const SwayOf& sway);

/// From @p from uphill to where the least of all counts of its Safety is largest, in @p rounds of at most @p reach m of an aircraft each. It ends at @p enough: more is not asked for.
/// What comes out also keeps the limits that a Safety does not know: the angle of the cables, and nobody in the jet of another.
Held safest(const Vehicle& vehicle, const HoldAsk& ask, const Held& from, const SwayOf& sway, int rounds, double reach, double enough, const HoldLimits& limits = {});

}  // namespace slung_load::whole
