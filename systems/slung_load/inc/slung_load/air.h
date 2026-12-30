#pragma once

/// @file
/// Air: what the air does to the load and to the aircraft. The simulator asks an Air and does not know which; another one takes its place without a change
/// there. PointAir feels the wind at the middle of each body. RoomAir is for a large load between walls: the jets of the rotors press on all of its faces, the
/// aircraft stir up a draft, and a wall draws a rotor near it.

#include "slung_load/load_shape.h"
#include "slung_load/random.h"
#include "slung_load/registry.h"
#include "slung_load/room.h"
#include "slung_load/vehicle.h"

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace slung_load {

/// A body on its way: place and speed in the world, rate in its own frame.
struct Moving
{
  Vec3               position{Vec3::Zero()}, velocity{Vec3::Zero()};
  Eigen::Quaterniond attitude{Eigen::Quaterniond::Identity()};
  Vec3               rate{Vec3::Zero()};
};

struct AirScene
{
  Moving                    load;
  std::array<Moving, kUavs> uav;
  std::array<double, kUavs> thrust{};            ///< N, of all rotors of each
  Vec3                      wind{Vec3::Zero()};  ///< that comes from outside
};

/// At the centre of mass, world.
struct Push
{
  Vec3 force{Vec3::Zero()}, torque{Vec3::Zero()};
};

class Air
{
public:
  virtual ~Air() = default;
  /// Time goes on.
  virtual void step(double /*dt*/) {}
  virtual Push onLoad(const AirScene& scene) const = 0;
  /// The air at an aircraft, that its rotors and its drag feel.
  virtual Vec3 flowAt(const AirScene& scene, int uav) const = 0;
  /// What it feels beside.
  virtual Push onAircraft(const AirScene& /*scene*/, int /*uav*/) const
  {
    return {};
  }
};

/// What the aircraft but number @p but (-1: all) blow at a place. The mean flow below a quadrotor as measured by Bauersfeld et al., "Robotics meets Fluid
/// Dynamics" (RA-L 2024): a turbulent jet, in lengths of the distance between opposite motors. Fitted from 2.5 lengths on; nearer it is taken as there. It is
/// there at once, and goes through whatever is in its way.
Vec3 jetsAt(const Vehicle& vehicle, const AirScene& scene, const Vec3& at, int but);
/// The same of one aircraft alone.
Vec3 jetAt(const Vehicle& vehicle, const AirScene& scene, const Vec3& at, int from);

class PointAir : public Air
{
public:
  /// @param jets  times what jetsAt() says
  PointAir(const Vehicle& vehicle, double jets) : vehicle_(vehicle), jets_(jets) {}
  Push onLoad(const AirScene& scene) const override;
  Vec3 flowAt(const AirScene& scene, int uav) const override;

private:
  Vec3 at(const AirScene& scene, const Vec3& place, int but) const;

  Vehicle vehicle_;
  double  jets_;
};

/// How a wind presses on a face. Nobody has measured it for a plate below rotors, so there are two, and a result has to hold with both.
class FaceLaw
{
public:
  virtual ~FaceLaw() = default;
  /// m^2/s^2: what stands for the square of the speed. @p into > 0 is the part of @p wind that goes into the face.
  virtual double square(const Vec3& wind, double into) const = 0;
};
/// "whole_wind": a wind along the face makes the push of a small one across it larger. "normal_wind": only what goes into the face counts.
const Registry<FaceLaw>& faceLaws();

struct RoomAirConfig
{
  LoadShape   shape{};
  double      drag{1.1};                ///< coefficient of a face
  std::string face_law{"whole_wind"};
  double      jets{1.0};                ///< times what jetsAt() says
  double      draft{0.0};               ///< m/s, RMS of its size, all axes together
  double      draft_time{2.0};          ///< s, over which it is alike
  double      turbulence{0.0};          ///< of a jet, wherever one blows: RMS of each axis over its mean speed there. A free round jet has about 0.25
  double      turbulence_time{0.1};     ///< s, over which that is alike: a width of the jet at its speed
  double      common{0.5};              ///< the part of its variance that all bodies feel alike
  std::optional<Room> room{};           ///< none: no walls
  double      wall_pull{0.1};           ///< most that a wall draws an aircraft with, over its weight
  double      wall_reach{0.15};         ///< m from the tip of a rotor, where that begins
  unsigned    seed{1};
};

class RoomAir : public Air
{
public:
  /// @throws std::invalid_argument for a load without a shape, a face law that does not exist, or a part that is not between 0 and 1.
  RoomAir(const Vehicle& vehicle, const RoomAirConfig& config);

  void step(double dt) override;
  Push onLoad(const AirScene& scene) const override;
  Vec3 flowAt(const AirScene& scene, int uav) const override;
  Push onAircraft(const AirScene& scene, int uav) const override;
  using Shakes = std::array<Vec3, kUavs>;
  /// The same with these shakes of the four jets, each with a deviation of 1, in the place of its own; so that a sway can be foretold.
  Push onLoad(const AirScene& scene, const Shakes& shakes) const;
  Vec3 flowAt(const AirScene& scene, int uav, const Shakes& shakes) const;
  /// What presses on the load on average over all drafts and shakes. It is more than what still jets do, since a wind presses with its square: what is to rest has to be held
  /// against this.
  Push meanOnLoad(const AirScene& scene) const;
  /// Of the load (-1) or an aircraft.
  Vec3 draft(int body) const;
  /// What blows at a place on a body: the jets, and how they shake.
  Vec3 jets(const AirScene& scene, const Vec3& at, int body, const Shakes& shakes) const;

private:
  Vehicle                          vehicle_;
  RoomAirConfig                    config_;
  std::unique_ptr<FaceLaw>         law_;
  Random                           random_;
  std::vector<LoadShape::Patch>    patches_;
  std::array<Vec3, kUavs + 2>      drafts_;  ///< common, load, aircraft; each with a deviation of 1
  Shakes                           shakes_;  ///< of each jet, the same: one jet knows nothing of the next
};

}  // namespace slung_load
