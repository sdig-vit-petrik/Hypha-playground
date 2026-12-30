#pragma once

/// @file
/// Design: from a plan of the load to a motion of the whole system that obeys the model (iterative LQR), and the time-varying gain about it. One for the
/// whole formation, and one for each way in which it can lose an aircraft. All of it is made before the flight and kept in a file; in flight there is a lookup.
///
/// The gain acts on the error of the state and on what no file knows (Unknown): since that is constant or slow, the backward pass sees what it
/// will do along the rest of the plan, and the gain answers before the error is there.

#include "slung_load/plan.h"
#include "slung_load/whole_model.h"

#include <array>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace slung_load::whole {

/// The size of an error that costs one. (Bryson's rule)
struct Weights
{
  double load_p = 0.01, load_v = 0.3, load_tilt = 0.3, load_rate = 2.0;
  double uav_p = 0.15, uav_v = 0.6, uav_tilt = 0.3, uav_rate = 3.0;
  double tension = 3.0;  // N, of a cable against the plan: a load is held by where the aircraft are, but how they share it must not drift
  double thrust = 8.0, torque = 1.0;                // against the reference
  double thrust_slew = 4.0, torque_slew = 0.7;  // a command against what the rotors give: how fast that changes, times the lag
  double gentle = 0.05;          // m, the load's place in the second gain, for when less is certain
  double force_time = 3.0;  // s, that a force on the load is taken to last
  // of a formation that has lost an aircraft
  double left_load_p = 0.03, left_uav_p = 0.3, left_force_time = 0.5;
  double left_uav_free = 1.0;  // m, the same while the motion is sought
  double left_apart = 1.4;  // m, between two aircraft: more than a plan needs, since they get there in a hurry
  double left_most = 4.0;  // m/s^2, that the load is asked for at most when an aircraft hangs on it
  double left_aside = 0.8;  // m, by which an aircraft that is free makes room
};

struct Knot
{
  World    x;
  Commands u{Commands::Zero()};
};

struct Gain
{
  Eigen::Matrix<float, kU, kX> x;
  Eigen::Matrix<float, kU, kP> d;
};

class Design
{
public:
  static constexpr double kStep = 0.005;
  static constexpr double kSettle = 4.0;  // s, of hover after the plan
  static constexpr double kRest = 3.0;    // s, of it that are flown. A motion of three aircraft moves again before its end: nothing there says that it has to stay
  static constexpr int    kInner = 3;  // steps of the model in one of the design

  /// Of the whole formation. It is read from @p folder if it was made before, and else kept there; not if that is empty.
  Design(const Vehicle& vehicle, const Plan& plan, const std::string& folder, const Weights& weights = {});

  /// Of what is left of it. Nobody says how three are to carry the load: the cable that is gone lets go a little more in each pass, and the three find their places as
  /// they please, as long as the load stays on its way.
  Design(const Vehicle& vehicle, const Plan& plan, const Left& left, const Design& whole, const std::string& folder,
         const Weights& weights = {});

  size_t         size() const { return knots_.size(); }
  const Knot&    knot(size_t k) const { return knots_[k]; }
  const Model&   model() const { return model_; }
  const Unknown& base() const { return base_; }  ///< what it takes for granted

  /// The reference at any time: between two knots in proportion, and kRest after the plan at rest.
  Knot at(double time) const;
  /// @p gentle: from 0, the one that holds the load as tightly as it can, to 1, the one that lets go before it does harm.
  Gain gainAt(double time, double gentle = 0) const;

  struct Slopes
  {
    Eigen::Matrix<double, kX, kX> x;
    Eigen::Matrix<double, kX, kU> u;
    Eigen::Matrix<double, kX, kP> d;
    Eigen::Matrix<double, 4, kX>  pull_x;  ///< of the four tensions
    Eigen::Matrix<double, 4, kP>  pull_d;
  };
  Eigen::Vector4d tensions(const World& x, const Unknown& d) const;
  Slopes slopes(const Knot& at) const { return this->slopes(at, base_); }
  /// @p quick: differences to one side; good enough while the motion is sought.
  Slopes slopes(const Knot& at, const Unknown& base, bool quick = false) const;

private:
  static constexpr int kPasses = 5;

  double last() const;  ///< the place of the last knot that is flown

  /// Improves the motion, @p most times or until there is nothing more to be had.
  void seek(int most);

  /// The way of the load that is nearest to the plan and never asks for more than @p most, m/s^2: with an aircraft hanging below it nobody flies a loop. Every kStep.
  static std::vector<Vec3> tame(const Plan& plan, size_t count, double most);

  /// The formation of the start, upright, along the tamed way.
  void wishUpright(const Plan& plan, const Design& whole);

  void wish(const Plan& plan);

  /// What the model makes of each knot, against the next one.
  void measure();

  /// What a motion costs.
  double costOf(const std::vector<Knot>& knots) const;
  /// The pulls against those that are wanted, N.
  Eigen::Vector4d uneven(const World& x, size_t k) const;
  static Commands given(const World& x);
  static Error notRotors();  ///< their weight belongs to the command against them

  /// Flies the changed motion; false when there is nothing more to be had.
  bool forward();

  /// By how much a motion goes over what the vehicle can do, in units that cost one: too little pull, too little or too much thrust, too much tilt, too
  /// near to each other.
  static constexpr int kLimits = 18;
  using Beyond = Eigen::Matrix<double, kLimits, 1>;
  Beyond beyond(const World& x) const;

  void sizes(Error& q, Commands& r, Commands& slew) const;

  /// @p improve: also the change of the commands that would bring the motion nearer to the wish.
  void backward(bool improve);

  static std::string fileOf(const std::string& folder, const Vehicle& vehicle, const Plan& plan, const Left& left, const Weights& weights);
  bool read(const std::string& file);
  void write(const std::string& file) const;

  Model                 model_;
  Unknown               base_{};
  Weights               weights_;
  std::vector<Knot>     wanted_, knots_;
  std::vector<Gain>     gains_, sharp_, gentle_;
  std::vector<Commands> ahead_;
  std::vector<Error>    gaps_;
  std::vector<Eigen::Vector4d> wanted_pulls_;
  bool                  free_start_{false};
  Error                 start_{Error::Zero()};
  double                missing_{0};
  Eigen::Matrix<double, kX, kX> end_p_{Eigen::Matrix<double, kX, kX>::Zero()};  ///< of the last pass: the next one begins with it
};

/// The designs for one plan: what flies, and what flies when an aircraft is lost.
struct Designs
{
  std::shared_ptr<const Design>                whole;
  std::array<std::shared_ptr<const Design>, 4> cut, dead;  ///< by the aircraft; none if they were not asked for
};

/// Takes from @p folder what is there and makes the others, on three threads: with @p losses nine designs, that take a minute and 20 MB each.
std::shared_ptr<const Designs> makeDesigns(const Vehicle& vehicle, const Plan& plan, const std::string& folder, bool losses = true);

/// All that is flown of a plan: the hover in which it begins, for as long as that takes, and the plan with the hover after it. (The gain with which a plan begins is one for
/// what comes; it does not hover well.)
struct Course
{
  std::shared_ptr<const Designs> before, plan;
  double                         before_start;  ///< s: when `before` begins. It is over for long
};
/// Of each plan. The hover before one is that after another that ends in the same formation; if there is none, designs are made for a hover alone.
std::map<std::string, Course> makeCourses(const Vehicle& vehicle, const std::map<std::string, Plan>& plans, const std::string& folder, bool losses = true);

/// Where they are kept if nobody says where: $XDG_CACHE_HOME/slung_load or ~/.cache/slung_load.
std::string designFolder();

}  // namespace slung_load::whole
