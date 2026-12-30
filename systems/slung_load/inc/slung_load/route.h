#pragma once

/// @file
/// Route: a way for a load and for the four who carry it, found together. A state is a pose of the load and the formation that has arrived there; one step slides the formation to a
/// neighbouring pose while it settles where it is safest, and is blocked when that is not safe enough anywhere on it. The first criterion is a limit for that safety, then the way is short.

#include "slung_load/holding.h"

#include <vector>

namespace slung_load::whole {

/// Of a load that keeps its height and its roll.
struct FloorPose
{
  Eigen::Vector2d position{0, 0};  ///< m, of the centre of mass
  double          yaw{0};          ///< rad, against HoldAsk::attitude
};

struct RouteAsk
{
  HoldAsk   hold;        ///< its attitude is that of yaw 0, and its position gives the height
  FloorPose start, goal;  ///< the goal is reached within half a cell
  SwayOf    sway;
  double    safe{7.0};   ///< deviations, that everything stays from trouble at least
  int       budget{4000};  ///< steps
  unsigned  seed{1};     ///< of the formations that the start is tried with
};

struct Stopover
{
  FloorPose pose;
  Held      held;
};

struct Route
{
  std::vector<Stopover> stops;  ///< none: not found
  double                worst{0};  ///< the least safety of all stops
  int                   steps{0};  ///< that were worked out
  const char*           why{""};   ///< there is none: "start", "blocked", or "budget"
};

/// Calls @p what for 0 to @p count - 1 on several threads, with stacks on which a gain has room.
void inParallel(int count, const std::function<void(int)>& what);

HoldAsk askAt(const HoldAsk& ask, const FloorPose& pose);

/// One step: from a formation at one pose to what it becomes at another. Empty if it is less safe than @p safe somewhere, or an aircraft would have to jump. Else all that is on the
/// way, without the beginning.
std::vector<Stopover> slide(const Vehicle& vehicle, const HoldAsk& ask, const Stopover& from, const FloorPose& to, const SwayOf& sway, double safe);

/// A* over a grid of poses, each with the formations that got there. The way of the load alone, which is quick to find, says how far it still is. A step is worked out only when it
/// is next, eight at a time, and the result does not depend on how many cores there are.
Route findRoute(const Vehicle& vehicle, const RouteAsk& ask);

/// The same way without its kinks: each stop but the first and the last is drawn to the middle between its neighbours, pose and pulls, as long as it stays as safe as @p ask wants.
Route smoothed(const Vehicle& vehicle, const RouteAsk& ask, Route route, int passes = 60);

}  // namespace slung_load::whole
