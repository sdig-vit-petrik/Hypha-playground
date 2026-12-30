#pragma once

/// @file
/// Two laws around UavIndi: IndiMpc, the MPC of the baseline above it, and Cascade, without any solver.

#include "indi_ride.h"
#include "indi_load.h"
#include "indi_nominal.h"
#include "indi_uav.h"
#include "slung_load/error_state.h"
#include "slung_load/load_filter.h"

namespace slung_load::lab {

/// The state of the art as Sun et al. (2025) have it: an MPC of the whole system that sends paths, and INDI on each aircraft.
class IndiMpc final : public Law
{
public:
  /// @param faithful  as in the paper: the whole of the felt force is taken away, the torque is incremental, nothing is learnt from a load cell, and a
  ///                  solve starts from the tensions and the turning of the cables that the last one planned
  /// @param before    as it was before it was made fit for the joint estimate and for stiff cables (sun_before, mpc_before)
  explicit IndiMpc(bool solver = true, bool faithful = false, bool before = false) : solver_(solver), faithful_(faithful), before_(before) {}

  void begin(const Vehicle& vehicle, const Plan& plan, double start) override
  {
    vehicle_ = vehicle, plan_ = plan, start_ = start, k_ = 0;
    pilot_.emplace(*vehicle_);
    IndiGains gains;
    if (!before_) {
      // A stiff cable (5 to 10 kN/m) makes of the aircraft's tilt a stiff spring too, up to 58 rad/s where cable and thrust are at right angles: a tight
      // attitude rings against it. And what the felt pull takes away has to be slower than the tilt (IndiGains::surprise).
      gains.tilt = knob("KR", 180), gains.tilt_rate = knob("KW", 22), gains.gyro = knob("GYRO", 0.005);
      gains.surprise = knob("SURP", 0.1), gains.along = knob("ALONG", 1);
      gains.position = knob("KP", 12), gains.velocity = knob("KV", 6);  // the best of four pairs in the loop
    } else if (faithful_) {
      gains.along = 1, gains.position = 12, gains.velocity = 6;
    }
    if (faithful_) {
      gains.learn = knob("LEARNT", 0) > 0, gains.incremental = knob("INCR", 1) > 0;
    }
    uavs_.assign(4, UavIndi(*vehicle_, gains));
    bodies_.assign(4, WholeBody(*vehicle_));
    solved_.reset();
    agreed_.fill(-1e9), beside_.fill(Vec3::Zero()), faster_.fill(Vec3::Zero());
    for (int i = 0; i < 4; ++i) {
      paths_[i] = own_[i] = ownPath(*vehicle_, *plan_, start, i);
      bodies_[i].follow(paths_[i]);
    }
    sent_.reset(), next_.reset();
  }

  Thrusts step(const Sight& sight) override
  {
    if (solver_ && k_ % 50 == 0 && sight.time - sight.formation_time < 0.1) {
      State seen = sight.formation;
      if (faithful_ && solved_) {
        const double place = std::clamp((sight.formation_time - *solved_) / FormationMpc::kStep, 0.0, FormationMpc::kSteps - 1e-9);
        const auto   n = static_cast<size_t>(place);
        const State  last = (static_cast<double>(n) + 1 - place) * pilot_->solution().knots.x[n] + (place - static_cast<double>(n)) * pilot_->solution().knots.x[n + 1];
        for (int i = 0; i < 4; ++i) {
          static const int resampled = static_cast<int>(knob("RESAMPLED", 3));
          if (resampled & 1) {
            seen.segment<3>(at::cable_rate(i)) = part(last, at::cable_rate(i));
          }
          if (resampled & 2) {
            seen[at::tension(i)] = last[at::tension(i)];
          }
        }
      }
      sent_ = pilot_->step(sight.time, sight.formation_time, seen, *plan_, start_, sight.outside);
      solved_ = sent_ ? std::optional(sight.time + FormationMpc::kStep) : std::nullopt;
      arrives_ = sight.time + 0.02;
    }
    if (sent_ && sight.time >= arrives_ - 1e-9) {
      next_ = std::move(sent_);
      sent_.reset();
    }
    if (next_ && sight.time >= (*next_)[0].start - 1e-9) {
      for (int i = 0; i < 4; ++i) {
        paths_[i] = (*next_)[i];
        bodies_[i].follow(paths_[i]);
      }
      next_.reset();
      alone_ = false;
    } else if (solver_ && !alone_ && k_ > 400 && sight.time > paths_[0].start + kAlone) {
      for (int i = 0; i < 4; ++i) {
        paths_[i] = goOver(paths_[i], own_[i], sight.time, 1.4);
        bodies_[i].follow(paths_[i]);
      }
      alone_ = true;
    }
    Thrusts result;
    for (int i = 0; i < 4; ++i) {
      Motion want = bodies_[i].at(sight.time);
      if (sight.learnt && !before_) {
        this->agree(sight, i, want);
      }
      uavs_[i].feel(sight.time, sight.own[i], want.pull.normalized());
      result[i] = uavs_[i].step(want);
    }
    ++k_;
    return result;
  }

private:
  /// Puts the path of aircraft @p i where the joint estimate has it. An aircraft that holds its place whatever its cable pulls must have the same picture of
  /// that place as the load and the other three: each cm between them is a pull that nobody planned, and in a stiff cable a large one.
  void agree(const Sight& sight, int i, Motion& want)
  {
    static const bool places = knob("PLACES", 1) > 0, cables = knob("CABLES", 1) > 0;
    static const double tau = knob("PTAU", 0.1);
    const Learnt& l = *sight.learnt;
    if (sight.formation_time > agreed_[i]) {
      const UavState& said = sight.heard[i].state;  // of the same time, as good as
      const double    dt = std::clamp(sight.formation_time - agreed_[i], 0.0, tau);
      agreed_[i] = sight.formation_time;
      beside_[i] += dt / tau * (l.uavs[i].position - said.position - beside_[i]);
      faster_[i] += dt / tau * (l.uavs[i].velocity - said.velocity - faster_[i]);
    }
    if (places) {
      want.centre -= beside_[i], want.velocity -= faster_[i];
    }
    if (cables) {
      const double less = 1 / vehicle_->cable_stiffness - l.give;
      want.centre += less * want.pull - (l.length[i] - vehicle_->cable_length) * want.pull.normalized();
      want.velocity += less * paths_[i].pullRate(sight.time);
    }
  }

  std::array<double, 4> agreed_{};
  std::array<Vec3, 4>   beside_{}, faster_{};  ///< m, m/s: where the joint estimate has an aircraft, from where that has itself
  bool                                        solver_, faithful_, before_, alone_{false};
  std::optional<double>                       solved_;  ///< the start of the last sound solution
  std::optional<Vehicle>                      vehicle_;
  std::optional<Plan>                         plan_;
  double                                      start_{0}, arrives_{0};
  long                                        k_{0};
  std::optional<FormationPilot>               pilot_;
  std::vector<UavIndi>                        uavs_;
  std::vector<WholeBody>                      bodies_;
  std::array<HookTrajectory, 4>               paths_, own_;
  std::optional<FormationPilot::Trajectories> sent_, next_;
};

/// Geometric control of the load on SE(3), and below it of its cables, without a solver:
///   load     its errors ask for a wrench beside that of the plan; the pulls that change least give it
///   cable    its direction is turned to that of its pull by the acceleration of the aircraft's hook, its tension is the aircraft's force along it
///   aircraft UavIndi
class Geometric final : public Law
{
public:
  struct Gains
  {
    double position{knob("LP", 12)}, velocity{knob("LV", 5)};      ///< of the load, 1/s^2, 1/s
    double turn{knob("LR", 12)}, rate{knob("LW", 5)};
    double direction{knob("CS", 40)}, swing{knob("CR", 9)};        ///< of a cable, 1/s^2, 1/s
    double stretch{knob("CL", 0)};                                  ///< 1/s, takes speed out of a cable's stretch
    double filter{knob("CF", 20)};                                  ///< 1/s, of the wanted directions
    double slack{knob("SP", 12)}, slack_rate{knob("SV", 6)};        ///< a cable that hangs loose is closed with these
    double ahead{knob("CB", 0)};
    double least{knob("TMIN", 1.5)};                                ///< N
    double integral{knob("DOB", 0)};                                ///< 1/s, of the observer of the load's disturbance
  };

  void begin(const Vehicle& vehicle, const Plan& plan, double start) override
  {
    v_ = vehicle, start_ = start;
    uavs_.assign(4, UavIndi(*v_, IndiGains{}));
    bodies_.assign(4, WholeBody(*v_));
    const long steps = std::max(1L, std::lround(plan.duration() / FormationMpc::kStep));
    way_ = {start, FormationMpc::kStep, {}};
    turns_.clear(), rates_.clear();
    for (int i = 0; i < 4; ++i) {
      bodies_[i].follow(ownPath(*v_, plan, start, i));
      cables_[i] = way_;
    }
    for (long k = 0; k <= steps; ++k) {
      const State x = plan.state(static_cast<double>(k) * way_.step), dx = FormationMpc::derivative(x, Input::Zero(), v_->still());
      way_.knots.push_back({part(x, at::position), part(x, at::velocity), part(dx, at::velocity), part(dx, at::body_rate)});
      Eigen::Quaterniond q = attitude(x).normalized();
      if (!turns_.empty() && q.dot(turns_.back()) < 0) {
        q.coeffs() *= -1;
      }
      turns_.push_back(q), rates_.push_back(part(x, at::body_rate));
      for (int i = 0; i < 4; ++i) {
        const Vec3 s = part(x, at::cable(i)), r = part(x, at::cable_rate(i)), a = part(x, at::cable_acceleration(i)), ds = r.cross(s);
        cables_[i].knots.push_back({s, ds, a.cross(s) + r.cross(ds), x[at::tension(i)] * s});
      }
    }
    shift_.fill(Vec3::Zero()), shifting_.fill(Vec3::Zero());
    force_off_.setZero(), torque_off_.setZero(), speed_.reset();
  }

  Thrusts step(const Sight& sight) override
  {
    constexpr double kDt = 0.001;
    const Vehicle&   v = *v_;
    const double     now = sight.time;
    // where the load should be
    const auto               want = way_.at(now);
    const double             place = std::clamp((now - way_.start) / way_.step, 0.0, static_cast<double>(turns_.size() - 1) - 1e-9);
    const auto               k = static_cast<size_t>(place);
    const double             part_of = place - static_cast<double>(k);
    const Eigen::Quaterniond turn_wanted = turns_[k].slerp(part_of, turns_[k + 1]);
    const Vec3               rate_wanted = (1 - part_of) * rates_[k] + part_of * rates_[k + 1], spin_wanted = want.pull;
    std::array<HookTrajectory::Knot, 4> cable;
    for (int i = 0; i < 4; ++i) {
      cable[i] = cables_[i].at(now);
      uavs_[i].feel(now, sight.own[i], direction_[i].squaredNorm() > 0 ? direction_[i] : cable[i].position);
    }

    // where it is: the estimate moved on to now
    const State& x = sight.formation;
    const double age = std::clamp(now - sight.formation_time, 0.0, 0.1);
    load_.velocity = part(x, at::velocity) + age * want.acceleration;
    load_.position = part(x, at::position) + age * part(x, at::velocity) + age * age / 2 * want.acceleration;
    load_.rate = part(x, at::body_rate) + age * spin_wanted;
    load_.attitude = attitude(x) * turnBy(age * part(x, at::body_rate));
    load_.mass = sight.outside.load_mass, load_.wind = sight.outside.wind;

    // the wrench that it needs
    const Eigen::Quaterniond to_load = load_.attitude.conjugate();
    const Vec3 error = want.position - load_.position, speed_error = want.velocity - load_.velocity;
    const Vec3 turn_error = to_load * rotationVector(turn_wanted * to_load);
    const Vec3 rate_there = to_load * (turn_wanted * rate_wanted), rate_error = rate_there - load_.rate;
    const Vec3 more = g_.position * error + g_.velocity * speed_error;
    const Vec3 more_spin = g_.turn * turn_error + g_.rate * rate_error;
    const Vec3 gravity(0, 0, -v.gravity);
    const Vec3 force = load_.mass * (want.acceleration + more - gravity) - v.drag(v.load_area, load_.velocity, load_.wind) - force_off_;
    const Vec3 spin = to_load * (turn_wanted * spin_wanted) + more_spin;
    const Vec3 torque = v.load_inertia.cwiseProduct(spin) + load_.rate.cross(v.load_inertia.cwiseProduct(load_.rate)) - torque_off_;

    // the pulls on the load nearest to those of the plan that give it
    std::array<Vec3, 4> pull;  // on the aircraft, world; the load feels the opposite
    Vec3 force_rest = force, torque_rest = torque;
    for (int i = 0; i < 4; ++i) {
      // the plan's, turned with the load
      pull[i] = cable[i].pull;
      force_rest += pull[i], torque_rest += v.load_hooks[i].cross(to_load * pull[i]);
    }
    this->share(to_load * force_rest, torque_rest);
    Thrusts result;
    const Vec3 load_acceleration = want.acceleration + more;
    for (int i = 0; i < 4; ++i) {
      pull[i] -= load_.attitude * share_[i];
      const Vec3 lever = load_.attitude * v.load_hooks[i], turning = load_.attitude * load_.rate;
      const UavState& uav = uavs_[i].state();
      // The hook where the planned tilt has it: a tilt swings the true one the wrong way first, and that must not be answered.
      const Motion motion = bodies_[i].at(now);
      const Vec3   hook = -v.lever() * motion.up;
      const Vec3 along = load_.position + lever - uav.position - hook;
      const Vec3 closing = load_.velocity + turning.cross(lever) - uav.velocity - motion.rate.cross(hook);
      const double length = std::max(along.norm(), 0.3);
      const Vec3 s = along / length, ds = (closing - closing.dot(s) * s) / length;
      direction_[i] = s;

      // the direction that the pull should have; what differs from the plan is smoothed so that it has derivatives
      const double size = std::max(pull[i].norm(), 1e-3);
      const Vec3   off = pull[i] / size - cable[i].position;
      const Vec3   bend = g_.filter * g_.filter * (off - shift_[i]) - 2 * g_.filter * shifting_[i];
      shift_[i] += kDt * shifting_[i], shifting_[i] += kDt * bend;
      const Vec3 s_wanted = (cable[i].position + shift_[i]).normalized();
      const Vec3 ds_wanted = cable[i].velocity + g_.ahead * shifting_[i], dds_wanted = cable[i].acceleration + g_.ahead * bend;
      const auto across = [&](const Vec3& a) { return Vec3(a - a.dot(s) * s); };
      const Vec3 dds = across(dds_wanted + g_.direction * (s_wanted - s) + g_.swing * (ds_wanted - ds)) - ds.squaredNorm() * s;
      const Vec3 dds_plan = cable[i].acceleration;

      const Vec3 hook_more = more + load_.attitude * more_spin.cross(v.load_hooks[i]);
      const double tension = std::max(pull[i].dot(s), g_.least);
      Vec3 uav_more = hook_more - v.cable_length * (dds - dds_plan);
      uav_more += g_.stretch * closing.dot(s) * s;
      const double loose = v.cable_length - 0.02 - length;
      if (loose > 0) {  // nothing pulls: the aircraft goes to where the cable is nearly tight
        uav_more += (-g_.slack * loose + (g_.slack_rate - g_.stretch) * closing.dot(s)) * s;
      }
      const Vec3 dds_felt = (load_acceleration - uavs_[i].acceleration()) / v.cable_length;
      const Vec3 changing = -v.cable_length * across(g_.direction * (ds_wanted - ds) + g_.swing * (dds_wanted - dds_felt));
      result[i] = uavs_[i].step(motion, tension * s, uav_more, changing);
    }
    return result;
  }

  const LoadFilter::Estimate& load() const { return load_; }

private:
  /// The least forces of the four hooks, in the frame of the load, that together are this force and this torque.
  void share(const Vec3& force, const Vec3& torque)
  {
    Eigen::Matrix<double, 6, 6> gram = Eigen::Matrix<double, 6, 6>::Zero();
    const auto skew = [](const Vec3& a) { return (Eigen::Matrix3d() << 0, -a.z(), a.y(), a.z(), 0, -a.x(), -a.y(), a.x(), 0).finished(); };
    for (int i = 0; i < 4; ++i) {
      const Eigen::Matrix3d h = skew(v_->load_hooks[i]);
      gram.topLeftCorner<3, 3>() += Eigen::Matrix3d::Identity();
      gram.bottomLeftCorner<3, 3>() += h, gram.topRightCorner<3, 3>() -= h;
      gram.bottomRightCorner<3, 3>() -= h * h;
    }
    Eigen::Matrix<double, 6, 1> wrench;
    wrench << force, torque;
    const Eigen::Matrix<double, 6, 1> y = gram.ldlt().solve(wrench);
    for (int i = 0; i < 4; ++i) {
      share_[i] = y.head<3>() - v_->load_hooks[i].cross(y.tail<3>());
    }
  }

  Gains                                   g_;
  std::optional<Vehicle>                  v_;
  double                                  start_{0};
  std::vector<UavIndi>                    uavs_;
  std::vector<WholeBody>                  bodies_;
  HookTrajectory                          way_;     ///< of the load; as pull its angular acceleration
  std::array<HookTrajectory, 4>           cables_;  ///< their directions
  std::vector<Eigen::Quaterniond>         turns_;
  std::vector<Vec3>                       rates_;
  LoadFilter::Estimate                    load_;
  std::array<Vec3, 4>                     share_, direction_{Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()}, shift_, shifting_;
  Vec3                                    force_off_, torque_off_;  ///< N, N m: what pushes the load and is in no model
  std::optional<Vec3>                     speed_;
};

/// The hooks follow the course by themselves and are asked for what brings the load back (Ride).
class Cascade final : public Law
{
public:
  struct Gains
  {
    double soft{knob("SOFT", 0.1)};                                   ///< s, in which it takes hold
    double learn{knob("LEARN", 0.4)};                                 ///< s, twice, over which the load's mass and the wind are smoothed
    double apart{knob("APART", 0.88)}, foresee{knob("FORE", 0.15)}, repel{knob("REPEL", 40)};  ///< m, s, 1/s^2: two aircraft that will be nearer push each other away
    double pull_most{knob("EMAX", 0.03)};                            ///< m, of the load's error, that is worked against
    int    many{static_cast<int>(knob("MANY", 2))};                   ///< cells that do not fit, for which nobody trusts what is felt
    double calm_wind{knob("BW", 1)};                                ///< of the wind, that is forgotten then: it was felt too
    double patience{knob("SLACK", 0.3)}, loose{knob("LOOSE", 0.06)};   ///< s, that a cable may be slack, and m, how far, before its aircraft leaves
    double turned{knob("TURNED", 0.7)};                              ///< cosine of the angle between a cable and its plan, beyond which the gains mean nothing
    double stand{knob("STAND", 0)};                                  ///< of a push along the cable, that such an aircraft withstands
    double alone{knob("AP", 8)}, alone_rate{knob("AV", 5)};           ///< 1/s^2, 1/s, of an aircraft with a slack cable
  };

  void begin(const Vehicle& vehicle, const Plan& plan, double start) override
  {
    v_ = vehicle, start_ = start;
    uavs_.assign(4, UavIndi(*v_, IndiGains{}));
    nominal_.emplace(*v_, plan, start, Ride::Weights{}.stiffness);
    std::vector<Ride::Knot> knots;
    for (size_t k = 0; k < nominal_->size(); ++k) {
      knots.push_back(knotOf(nominal_->at(start + static_cast<double>(k) * nominal_->step(), v_->still())));
    }
    static std::map<std::pair<size_t, double>, std::shared_ptr<const Ride>> known;  // the gains of a plan are found once
    auto& ride = known[{knots.size(), part(plan.state(0), at::position).x()}];
    if (!ride) {
      ride = std::make_shared<const Ride>(*v_, knots, nominal_->step());
    }
    ride_ = ride;
    given_.setZero(), giving_.setZero(), sum_.setZero(), cross_ = 0;
    alone_.fill(0.0), slack_.fill(0.0), blind_ = 0;
    outside_ = nearly_ = v_->still();
    const Course first = nominal_->at(start, outside_);
    for (int i = 0; i < 4; ++i) {
      cables_[i] = first.uavs[i].pull.normalized();
    }
    newest_ = -1, oldest_ = 0, sense_.reset(), heard_formation_ = felt_ = -1e9, honest_ = weighed_ = 0;
  }

  Thrusts step(const Sight& sight) override
  {
    constexpr double kDt = 0.001;
    const Vehicle&   v = *v_;
    const double     now = sight.time;
    const bool       flying = now > start_;  // before, all is held
    const double     hold = std::clamp((now - start_) / g_.soft, 0.0, 1.0);

    // each aircraft by itself, and what it tells the others
    if (sight.formation_time > heard_formation_) {
      age_ = std::clamp(now - sight.formation_time, 0.0, 0.05);  // of all that comes over the wire
    }
    Packet said;
    said.time = now;
    for (int i = 0; i < 4; ++i) {
      uavs_[i].feel(now, sight.own[i], cables_[i], outside_.wind);
      said.uavs[i] = uavs_[i].state(), said.pulls[i] = this->pullOf(i), said.accelerations[i] = uavs_[i].acceleration();
      said.given.segment<3>(3 * i) = given_.segment<3>(3 * i), said.giving.segment<3>(3 * i) = giving_.segment<3>(3 * i);
      said.alone[i] = alone_[i], said.doubted += !uavs_[i].agrees() && !uavs_[i].pushed();
      said.calm = said.calm && !uavs_[i].pushed() && heard_pull_[i] > 2 * kSlack;
    }
    wire_[++newest_ % wire_.size()] = said;
    oldest_ = std::max(oldest_, newest_ - static_cast<long>(wire_.size()) + 1);
    while (oldest_ < newest_ && wire_[(oldest_ + 1) % wire_.size()].time <= now - age_ + 1e-9) {
      ++oldest_;
    }
    const Packet& heard = wire_[oldest_ % wire_.size()];
    const double  age = now - heard.time;

    this->seeLoad(sight, heard, flying);
    Course           want = nominal_->at(now, outside_);
    const Ride::Knot knot = knotOf(want);

    // the errors as everybody knows them, of what was heard moved on to now
    Ride::Error error = Ride::Error::Zero();
    const Vec3 off = load_.position - want.position;
    error.segment<3>(Ride::kLoad) = std::min(1.0, g_.pull_most / std::max(off.norm(), 1e-9)) * off;  // a load that is pushed is not torn at: it would tip over
    if (flying) {
      sum_ = (sum_ + kDt * error.segment<3>(Ride::kLoad)).cwiseMax(-kSumMost).cwiseMin(kSumMost);
    }
    error.segment<3>(Ride::kSum) = sum_;
    if (flying) {
      double cross = 0;
      for (int i = 0; i < 4; ++i) {
        cross += Ride::kPair[i] / 4 * (1 - heard.alone[i]) * (heard.pulls[i].norm() - want.uavs[i].pull.norm());
      }
      cross_ = std::clamp(cross_ + kDt * cross, -kCrossMost, kCrossMost);
    }
    error[Ride::kCross] = cross_;
    error.segment<3>(Ride::kTurn) = rotationVector(load_.attitude * want.turn.conjugate());
    error.segment<3>(Ride::kSpeed) = load_.velocity - want.velocity;
    error.segment<3>(Ride::kRate) = load_.rate - want.rate;
    const double light = std::clamp(outside_.load_mass / v.load_mass, 0.2, 1.0);  // a light load needs less to be moved, and its cables have less to give
    error.head<12>() *= light, error.segment<3>(Ride::kSum) *= light;
    const auto uav_error = [&](int i, const Vec3& position, const Vec3& velocity, double pull, double alone, const Vec3& given, const Vec3& giving) {
      const Motion& m = want.uavs[i];
      const Vec3    s = m.pull.normalized(), lever = v.load_hooks[i];
      Vec3          hook = position - m.centre;
      // How far a cable is stretched no position says: 1 cm is 7 N. Its pull does. So the hook is taken to be where the pull has it, along the cable.
      const Vec3   apart = off + load_.attitude * lever - want.turn * lever - hook - ride_->swung(knot, i, given);
      const double longer = (v.cable_length * s + apart).norm() - v.cable_length;
      const double seen = (pull - m.pull.norm()) / ride_->weights().stiffness;
      hook += (longer - seen) * s;
      Eigen::Matrix<double, 12, 1> e;
      e << (1 - alone) * hook, (1 - alone) * (velocity - m.velocity), given, giving;
      return e;
    };
    const auto put = [&](Ride::Error& to, int i, const Eigen::Matrix<double, 12, 1>& e) {
      to.segment<3>(Ride::kHook + 3 * i) = e.segment<3>(0), to.segment<3>(Ride::kHookSpeed + 3 * i) = e.segment<3>(3);
      to.segment<3>(Ride::kGiven + 3 * i) = e.segment<3>(6), to.segment<3>(Ride::kGiving + 3 * i) = e.segment<3>(9);
    };
    for (int i = 0; i < 4; ++i) {
      const UavState& u = heard.uavs[i];
      const Vec3&     a = heard.accelerations[i];
      const Vec3      given = heard.given.segment<3>(3 * i), giving = heard.giving.segment<3>(3 * i);
      put(error, i, uav_error(i, u.position + age * u.velocity + age * age / 2 * a, u.velocity + age * a, heard.pulls[i].norm(), heard.alone[i], given + age * giving, giving));
    }

    // One cell that does not fit is a cell that lies. Two are an aircraft model that does not fit: then the feeling that carries the load's estimate is
    // no better, and each aircraft keeps to its own part of the course, which needs neither.
    blind_ = std::clamp(blind_ + (heard.doubted >= g_.many ? kDt : -kDt) / kBlind, 0.0, 1.0);
    const bool falls = std::ranges::count_if(slack_, [](double s) { return s > 0.02; }) >= 3;  // nothing holds the load
    Thrusts result;
    for (int i = 0; i < 4; ++i) {
      const Motion&   m = want.uavs[i];
      const UavState& uav = uavs_[i].state();
      const double    pull = heard_pull_[i];
      cables_[i] = (load_.position + load_.attitude * v.load_hooks[i] - uav.position - uav.attitude * v.uav_hook).normalized();
      if (!cables_[i].allFinite()) {
        cables_[i] = m.pull.normalized();
      }

      // An aircraft whose cable is slack does nothing for the load; it goes to its own place and the others do not count on it.
      slack_[i] = pull < kSlack ? slack_[i] + kDt : 0.0;
      const double loose = v.cable_length - (load_.position + load_.attitude * v.load_hooks[i] - uav.position - uav.attitude * v.uav_hook).norm();
      alone_[i] = slack_[i] > (falls || loose > g_.loose ? 0.02 : g_.patience) || cables_[i].dot(m.pull) < g_.turned * m.pull.norm() ? 1.0 : pull > 2 * kSlack ? std::max(0.0, alone_[i] - kDt / kTogether) : alone_[i];

      // it takes hold softly; and of itself it knows more than the others, and at once
      const Vec3  given = given_.segment<3>(3 * i), giving = giving_.segment<3>(3 * i);
      Ride::Error mine = error;
      put(mine, i, uav_error(i, uav.position, uav.velocity, pull, alone_[i], given, giving));
      const Vec3 course = g_.alone * (m.centre - uav.position) + g_.alone_rate * (m.velocity - uav.velocity);
      const Vec3 asked = (1 - blind_) * hold * ride_->asks(now - start_, mine, i) + blind_ * course;
      const Vec3 lever = v.load_hooks[i];
      const Vec3 moved = off + load_.attitude * lever - want.turn * lever;  // of the load's hook, which it stays with
      const Vec3 moving = error.segment<3>(Ride::kSpeed) + load_.attitude * load_.rate.cross(lever) - want.turn * want.rate.cross(lever);
      const double with = std::min(1.0, kWithMost / std::max(moved.norm(), 1e-9));  // but not where it falls
      const Vec3 itself = g_.alone * (m.centre + with * moved - uav.position) + g_.alone_rate * (m.velocity + with * with * moving - uav.velocity);
      Vec3       ask = (1 - alone_[i]) * asked + alone_[i] * itself;
      ask *= std::min(1.0, kAskMost / std::max(ask.norm(), 1e-9));
      for (int j = 0; j < 4; ++j) {  // whatever the load wants, two aircraft do not touch
        const Vec3   from = uav.position - heard.uavs[j].position - age * heard.uavs[j].velocity;
        const double apart = std::max(from.norm(), 0.1), closing = (uav.velocity - heard.uavs[j].velocity).dot(from) / apart;
        if (const double soon = apart + g_.foresee * std::min(closing, 0.0); j != i && soon < g_.apart) {
          ask += std::min(kAskMost, g_.repel * (g_.apart - soon)) * from / apart;
        }
      }
      // It is told not what is asked but what the gains count on that it does: the same a moment later, of which the derivatives are known, so
      // that the attitude has not to run after it.
      const Vec3 coming = ride_->coming(knot, i, ask, given, giving);
      giving_.segment<3>(3 * i) += kDt * coming;
      given_.segment<3>(3 * i) += kDt * giving_.segment<3>(3 * i);
      result[i] = uavs_[i].step(m, m.pull, given, giving, coming, g_.stand * alone_[i]);
    }
    return result;
  }

  const LoadFilter::Estimate& load() const { return load_; }
  /// For who looks on: s that the load cells have fitted, then the load's mass, and what each aircraft knows of its rotors.
  std::array<double, 5> doubts() const { return {honest_, uavs_[0].agreement(), uavs_[1].agreement(), uavs_[2].agreement(), uavs_[3].agreement()}; }
  const Outside& outside() const { return outside_; }
  const UavIndi& uav(int i) const { return uavs_[i]; }

private:
  static constexpr double kSumMost = 0.05;     // m s
  static constexpr double kCrossMost = 5.0;    // N s
  static constexpr double kWithMost = 0.15;    // m
  static constexpr double kSlack = 0.7, kGuessed = 5.0;  // N
  static constexpr double kBlind = 0.4;        // s, to go over
  static constexpr double kTogether = 0.3;     // s, in which an aircraft comes back into the formation
  static constexpr double kAskMost = 12.0;     // m/s^2

  /// The pull of cable @p i on its aircraft: what is felt, unless something else pushes that aircraft. Then only how far the load is says whether it pulls.
  Vec3 pullOf(int i)
  {
    Vec3 pull = uavs_[i].pull();
    if (uavs_[i].pushed()) {
      const UavState& uav = uavs_[i].state();
      const double    apart = (load_.position + load_.attitude * v_->load_hooks[i] - uav.position - uav.attitude * v_->uav_hook).norm();
      pull = kGuessed * std::clamp((apart - v_->cable_length + 0.04) / 0.04, 0.0, 1.0) * cables_[i];
    }
    heard_pull_[i] = pull.norm();
    return pull;
  }

  /// What the aircraft tell each other, `wire` seconds late.
  struct Packet
  {
    double                  time;
    std::array<UavState, 4> uavs;
    std::array<Vec3, 4>     pulls, accelerations;
    Ride::Asked             given, giving;
    std::array<double, 4>   alone;
    int                     doubted{0};    ///< load cells that say what cannot be
    bool                    calm{true};    ///< nothing pushes an aircraft, no cable is slack
  };

  /// The load, its mass and the wind, moved on to now.
  void seeLoad(const Sight& sight, const Packet& heard, bool flying)
  {
    constexpr double kDt = 0.001;
    const double     now = sight.time;
    if (heard.time > felt_) {
      felt_ = heard.time;
      if (sense_ && sense_->started() && flying && heard_steps_++ % 2 == 0) {
        sense_->step(heard.time, heard.uavs, heard.pulls, outside_.load_mass, heard.calm);
      }
    }
    const bool fresh = sight.formation_time > heard_formation_;
    honest_ = heard.doubted == 0 ? std::min(honest_ + kDt, 1.0) : 0.0;
    if (fresh) {
      heard_formation_ = sight.formation_time;
      const State&        x = sight.formation;
      const double        later = std::clamp(heard.time - sight.formation_time, -0.05, 0.05);
      LoadSense::Estimate e;
      e.velocity = part(x, at::velocity), e.position = part(x, at::position) + later * e.velocity, e.rate = part(x, at::body_rate);
      e.attitude = attitude(x) * turnBy(later * e.rate);
      if (!flying) {
        sense_.emplace(*v_);
        sense_->hear(heard.time, e);
      } else if (sense_ && honest_ > 0.05) {
        sense_->hear(heard.time, e);
      }
    }
    if (!sense_) {
      return;
    }
    // how heavy it is, the aircraft feel; it is not said by a filter that takes a load for half as heavy only after long doubt
    const Course plan = nominal_->at(heard.time, nearly_);
    const Vec3   needed = plan.acceleration + Vec3(0, 0, v_->gravity);
    Vec3         held = v_->drag(v_->load_area, plan.velocity, outside_.wind);
    for (const Vec3& pull : heard.pulls) {
      held -= pull;
    }
    const double mass = std::clamp(held.dot(needed) / needed.squaredNorm(), 0.3, 5.0);
    if (!flying) {
      weighed_ += kDt;
      nearly_.load_mass += std::min(1.0, kDt / weighed_) * (mass - nearly_.load_mass);
      outside_.load_mass = nearly_.load_mass;
    } else {
nearly_.load_mass += kDt * std::clamp((mass - nearly_.load_mass) / 2.0, -0.1, 0.1);  // so slowly that a push does not count
      nearly_.wind += kDt / g_.learn * ((1 - g_.calm_wind * blind_) * sense_->estimate().wind - nearly_.wind);
      outside_.load_mass += kDt / g_.learn * (nearly_.load_mass - outside_.load_mass);
      outside_.wind += kDt / g_.learn * (nearly_.wind - outside_.wind);
    }
    const LoadSense::Estimate& e = sense_->estimate();
    const double               age = std::clamp(now - sense_->time(), 0.0, 0.1);
    load_.velocity = e.velocity + age * plan.acceleration;
    load_.position = e.position + age * e.velocity + age * age / 2 * plan.acceleration;
    load_.rate = e.rate + age * plan.spin_up;
    load_.attitude = e.attitude * turnBy(age * e.rate);
  }

  static Ride::Knot knotOf(const Course& c)
  {
    Ride::Knot knot{c.turn, c.rate, {}, {}, {}};
    for (int i = 0; i < 4; ++i) {
      knot.pull[i] = c.uavs[i].pull, knot.up[i] = c.uavs[i].up, knot.thrust[i] = std::max(c.uavs[i].thrust, 10.0);
    }
    return knot;
  }

  Gains                       g_;
  std::optional<Vehicle>      v_;
  double                      start_{0};
  std::vector<UavIndi>        uavs_;
  std::optional<Nominal>      nominal_;
  std::shared_ptr<const Ride> ride_;
  Outside                     outside_{}, nearly_{};  ///< the second: before the last smoothing
  std::array<double, 4>       heard_pull_{};
  std::array<Vec3, 4>         cables_;                 ///< down to the load
  std::array<Packet, 64>      wire_{};  ///< a ring
  long                        newest_{-1}, oldest_{0};
  double                      age_{0.005}, heard_formation_{-1e9}, felt_{-1e9}, honest_{0}, weighed_{0};
  long                        heard_steps_{0};
  std::optional<LoadSense>    sense_;
  LoadFilter::Estimate        load_;
  Ride::Asked                 given_, giving_;
  Vec3                        sum_;                    ///< m s, of the load's error
  double                      cross_{0};               ///< N s
  double                      blind_{0};
  std::array<double, 4>       alone_, slack_;          ///< how much an aircraft flies by itself; s that its cable has been slack
};

inline std::unique_ptr<Law> makeIndi(const std::string& name)
{
  if (name == "path") {
    return std::make_unique<IndiMpc>(false, false, true);
  }
  if (name == "mpc" || name == "mpc_before") {
    return std::make_unique<IndiMpc>(true, false, name != "mpc");
  }
  if (name == "sun" || name == "sun_before") {
    return std::make_unique<IndiMpc>(true, true, name != "sun");
  }
  if (name == "geometric") {
    return std::make_unique<Geometric>();
  }
  return std::make_unique<Cascade>();
}

}  // namespace slung_load::lab
