#pragma once

/// @file
/// WholeLaw: one gain for the whole system, looked up along the plan at 1 kHz, on one filter that knows everything (JointPair).
///
///   u = u_plan(t) - K(t) (x - x_plan(t)) - K_d(t) d
///
/// x: the load, the aircraft as rigid bodies, their rotors. d: what no file knows, as the filter has learnt it. What is known is some milliseconds old and is
/// moved on to now with the model and the same gain.
///
/// A cable that breaks and an aircraft whose rotors stop are found, and from then on the gain is the one that was made for the three that are left.

#include "slung_load/joint_filter.h"
#include "slung_load/whole_design.h"

#include <array>
#include <memory>
#include <optional>

namespace slung_load::whole {

/// What an aircraft says of itself.
struct Itself
{
  Eigen::Quaterniond attitude{Eigen::Quaterniond::Identity()};
  Vec3               rate{Vec3::Zero()};  ///< body
  Rotors             rotor_speeds{};      ///< counted
};

/// What the law is given.
struct Seen
{
  double                               time{0};   ///< s, now
  double                               known{0};  ///< s, the time of all that follows but `own`
  State                                formation{State::Zero()};
  Outside                              outside{};
  Learnt                               learnt{};
  std::array<Itself, 4>                heard{};
  std::optional<std::array<Itself, 4>> own{};     ///< the same at `time`, if each aircraft works out its own part: it takes that for itself, and `heard` for the others
};

using Thrusts = std::array<Rotors, 4>;

/// What is known of the whole system at one time.
struct Guess
{
  World   x;
  Unknown d;
};

/// Finds out that an aircraft no longer carries its part, from what everybody hears.
class Loss
{
public:
  /// @p last: what the rotors were told in the last step. @p stretch: m, by which a cable is longer than it is without a pull.
  std::optional<Left> look(const Vehicle& vehicle, double dt, const std::array<Itself, 4>& heard, const Thrusts& last, const std::array<double, 4>& stretch,
                           const std::array<double, 4>& tension);

private:
  static constexpr double kSlow = 0.1;          // s
  static constexpr double kStretched = 0.02, kFar = 0.15;  // m: a whole cable that is 2 cm too long pulls with 10 N or more
  static constexpr double kSoon = 0.25;         // s
  Thrusts                 wanted_{};
  std::array<double, 4>   still_{}, loose_{}, pulled_{};
};

class WholeLaw
{
public:
  static constexpr double kPeriod = 0.001;  // s, between two steps

  explicit WholeLaw(const Vehicle& vehicle) : vehicle_(vehicle) {}

  /// Flies along these designs, whose plan starts at @p start; before it hovers where that begins, and after it where it ends. From what is flown now it goes over within
  /// @p over seconds. An aircraft that is lost stays lost.
  void fly(std::shared_ptr<const Designs> designs, double start, double over = 0);

  /// @p watch: look whether an aircraft is lost. Not while everything is held.
  Thrusts step(const Seen& seen, bool watch);

  const Guess&  guess() const { return guess_; }
  const Reference& design() const { return *design_; }
  double        gentle() const { return gentle_; }
  const std::optional<Left>& left() const { return left_; }  ///< who is lost, once one is
  double        lostAt() const { return lost_at_; }          ///< s, when that was found
  /// What is flown.
  Knot reference(double time) const { return this->wantedAt(time); }

private:
  static constexpr double kNever = 1e12;  // s

  Pushing pushOf(int i, const Itself& itself) const;

  const Reference* designFor(const std::optional<Left>& left) const;

  Guess look(const Seen& seen);

  /// What an aircraft that hangs on the load pulls with.
  void hanging(int i, const Seen& seen, Guess& g) const;

  void watch(const Seen& seen, Guess& guess, double dt);

  /// The motion that is flown. After a loss it goes from the old one to that of the three that are left, and before a plan to where that begins.
  Knot onTheWay(double time) const;

  /// The same, where it is after giving way.
  Knot wantedAt(double time) const;

  /// The formation may be anywhere: moved as one, nothing pulls otherwise. After a loss the load can be further from its plan than the gain is made for. Then all of the
  /// plan goes with it but for the last bit, and comes back at the pace of that bit.
  void giveWay(const Body& load, double time);

  /// On the way to their new places two aircraft may come near to each other. Then what they are to fly moves apart. (With all four it does harm: in the loop they are planned near.)
  void keepApart(const World& x, World& want) const;

  /// With all four they are planned near to each other for a moment, and that is no reason to do anything. But when what they are off by is about to bring two of them so near that
  /// their rotors could touch, what they are to fly moves apart by that much.
  static constexpr double kSoon = 0.25;  // s
  void notTouch(const World& x, World& want, const World& later) const;

  /// A load that is far off its plan is not brought back faster by pulling harder: its cables are slack or soon will be. What the gain sees of it ends somewhere.
  Error within(Error e) const;

  /// The torque that the gain asks for is that of a tilt which it wants and has not. That tilt can be read back from it, and is kept within
  /// a cone about upright: far off the plan the straight line of the gain would else turn an aircraft over.
  void upright(int i, Vec3& own, const Knot& want, const Gain& gain, const Error& fresh) const;

  /// With 4 kg swinging below, the load may be thrown up between the aircraft, and those whose cables it leaves slack are far from where the gain is made for: they go to their
  /// places by themselves: 1, and back to 0 over some time after the cable has closed. (With four aircraft, or a cable cut, the gain alone does better.)
  double slack(int i, const World& x, const Unknown& d, double now);

  /// One aircraft by itself: along its own part of the plan, with the pull that its cable has.
  Vec3 single(int i, const World& mine, const Knot& want, const Unknown& d) const;

  /// The gain is made in still air, where the drag has a slope only as far as things move. The rest of what a wind does, the square of it, counts as a force.
  Params known(const Unknown& d, const World& want) const;

  /// Moves the guess on from one time to another, as the model and this very law would.
  void ahead(Guess& g, double from, double to) const;

  Rotors rotors(int i, const Body& me, const Vec3& command, const Body& want) const;

  static constexpr double kOverCut = 0.3, kOverHangs = 0.5;    // s, to the motion of three
  static constexpr double kReach = 0.3, kReachSpeed = 2.5;     // m, m/s, of the load from the plan, before the plan goes along
  static constexpr double kTiltMost = 78.0 / 57.3, kTurnMost = 60.0 / 57.3;  // from upright, and from the plan
  static constexpr double kBack = 0.15;                        // s
  static constexpr double kNear = 0.85, kApart = 1.2;          // m, between two aircraft: of four, of three
  static constexpr double kStrangeFrom = 3.0, kStrangeTo = 10.0;  // N
  static constexpr double kLeast = 8.0;                        // N, of an aircraft: below it the rotors have no torque

  Vehicle                        vehicle_;
  std::shared_ptr<const Designs> designs_;
  const Reference*                  design_{nullptr};
  double                         start_{0}, last_{-kNever};  ///< s: of the plan, and the last step
  Loss                           loss_;
  std::optional<Left>            left_;
  double                         lost_at_{kNever};
  double                         over_{kOverCut}, over_from_{kNever};  ///< s: how long, and since when it goes over from one motion to another
  Error                          jump_{Error::Zero()};                 ///< of the motion, at that moment
  Vec3                           shift_{Vec3::Zero()}, shift_v_{Vec3::Zero()};
  std::array<double, 4>          slack_{-kNever, -kNever, -kNever, -kNever};
  double                         gentle_{0};
  std::array<double, 4>          strength_{1, 1, 1, 1};
  Guess                          guess_{};
  Thrusts                        told_{};
};

}  // namespace slung_load::whole
