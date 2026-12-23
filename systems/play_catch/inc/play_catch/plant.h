#pragma once

/// @file
/// Plant: three aircraft, the net between them and the ball, in MuJoCo. The net is a grid of points with edges that do not
/// stretch, its corners hang on strings that can only pull, and MuJoCo works out the contacts. The rotors and the air push here.

#include "play_catch/setup.h"

#include "slung_load/random.h"

#include <mujoco/mujoco.h>

#include <limits>
#include <memory>
#include <vector>

namespace play_catch {

struct Effects
{
  bool     rotor_lag{false};
  bool     noise{false};     ///< of the sensors (sensors.h)
  bool     mismatch{false};  ///< the plant is not quite the one of the file
  bool     wind{false};
  unsigned seed{1};          ///< of all that is drawn

  double thrust_off{0.05}, ball_mass_off{0.05}, ball_drag_off{0.1};  ///< parts, at most
};

/// What touched what in the last step.
struct Touch
{
  bool ball_net{false}, ball_ground{false};
  bool aircraft{false};  ///< the ball, the net, a string, the ground or another aircraft touched one
};

class Plant
{
public:
  static constexpr double kStep = 0.001;

  explicit Plant(const Setup& setup, const Effects& effects = {});

  /// The aircraft hover with the net level at its waiting place, the ball lies where @p ball says, at rest.
  void reset(const Vec3& ball);
  /// One step of 1 ms. The thrusts are commands: what they would be at once with the rotors of the file.
  void step(const std::array<Rotors, kAircraft>& thrusts);

  /// From the next step on a hand has the ball, there, and moves it so. @p acceleration is what its accelerometer feels.
  void hold(const Flight& ball, const Vec3& acceleration);
  void release()
  {
    held_.reset();
  }

  double   time() const;  ///< s, since the reset
  UavState aircraft(int i) const;
  Flight   ball() const;
  /// All forces but gravity over the mass, in the last step: of an aircraft in its own frame, of the ball in the world.
  Vec3 specificForce(int i) const
  {
    return specific_force_[i];
  }
  Vec3 ballSpecificForce() const
  {
    return ball_force_;
  }
  Rotors rotorSpeeds(int i) const
  {
    return speeds_[i];
  }
  /// How the air moves there: the draught, and the wash of the aircraft but for @p but.
  Vec3  air(const Vec3& place, int but = -1) const;
  Touch touching() const
  {
    return touch_;
  }
  /// The points of the net, row by row; corner i belongs to aircraft i.
  std::vector<Vec3> net() const;
  Vec3              corner(int i) const;

private:
  struct Held
  {
    Flight ball;
    Vec3   acceleration;
  };
  struct Body
  {
    int id, qpos, dof;
  };
  Body body(const std::string& name) const;
  Vec3 at(int body) const
  {
    return Eigen::Map<const Vec3>(data_->xpos + 3 * body);
  }
  void look();
  void blow();  ///< works out what the aircraft blow

  Setup                                               setup_;
  Effects                                             effects_;
  slung_load::Random                                  random_;
  std::array<double, kAircraft>                       thrust_factor_;
  double                                              ball_mass_, ball_drag_;
  Vec3                                                wind_{Vec3::Zero()};
  struct Wash
  {
    Vec3   from, along;
    double strength;  ///< its speed times its width, m^2/s
  };
  std::array<Wash, kAircraft> wash_{};
  long                                                steps_{0};
  std::array<Rotors, kAircraft>                       speeds_{};
  std::array<Vec3, kAircraft>                         specific_force_;
  Vec3                                                ball_force_{Vec3::Zero()};
  std::optional<Held>                                 held_;
  Touch                                               touch_;
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)>   data_{nullptr, mj_deleteData};
  std::array<Body, kAircraft>                         aircraft_;
  Body                                                ball_;
  std::vector<int>                                    points_;  ///< bodies
  std::array<int, kAircraft>                          corners_;
  int                                                 ball_geom_, ground_geom_;
};

}  // namespace play_catch
