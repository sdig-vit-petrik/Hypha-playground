#pragma once

/// @file
/// KoopmanLaw: one linear gain on a lifted state of the whole formation, 1000 times a second. Every aircraft can compute the whole of it:
/// it uses what it hears of the others and, of itself, what it knows at once.

#include "koopman_observer.h"
#include "law.h"

#include <filesystem>
#include <mutex>
#include <string_view>

extern char** environ;

// beside the plans: what earlier flights felt, and gains once computed
#ifndef RESIDUAL_FOLDER
#define RESIDUAL_FOLDER LOOP_PLAN "/../../lab"
#endif
#ifndef CACHE_FOLDER
#define CACHE_FOLDER LOOP_PLAN "/../../../../build/lab/koopman/cache"
#endif

namespace slung_load::lab {

class KoopmanLaw : public Law
{
public:
  using Formation = koopman::Formation;

  void begin(const Vehicle& vehicle, const Plan& plan, double start) override
  {
    profile_ = koopman::Profile::load(std::filesystem::path(RESIDUAL_FOLDER).lexically_normal().string() + "/koopman_residual_" +
                                      (plan.duration() < 2 ? "hover" : plan.duration() > 12 ? "loop" : "back") +
                                      (plan.state(0)[at::cable(0) + 2] > -0.7 ? "_wide" : "") + ".txt");
    tables_ = tablesFor(vehicle, plan, profile_);
    model_ = tables_->front().model, start_ = start, stamp_.reset(), said_.fill({}), taut_.fill(1.0), hangs_.fill(0.0), soft_ = 0, torn_ = 0, turn_ = 0, wire_ = 1.0, formation_time_ = -1e9;
  }

  Thrusts step(const Sight& sight) override
  {
    observe(sight);
    if (!stamp_) {
      Thrusts idle;
      for (Rotors& r : idle) {
        r.fill((4 * model_.c.uav_mass + model_.c.load_mass) * model_.c.gravity / 16);
      }
      return idle;
    }
    // from the time of what was heard to now, with the commands that were given since
    now_ = observer_.x;
    koopman::Unknown unknown_ = observer_.o;
    const int behind = std::clamp(static_cast<int>(std::lround((sight.time - *stamp_) / kTick)), 0, kMemory - 1);
    if (sight.time > start_ + 1e-9) {
      for (int k = behind; k > 0; --k) {
        unknown_.known = profile_.at(sight.time - start_ - k * kTick);
        model_.step(now_, said_[(turn_ - k + kMemory) % kMemory], unknown_, kTick);
      }
    }
    koopman::Command command;
    Thrusts          thrusts;
    const double t = sight.time - start_, row = (*tables_)[0].row(t);
    const auto   nominal = (*tables_)[0].at(t);
    const koopman::Error common = apart(now_, nominal.x);
    // each aircraft with what it knows of itself: how it is tilted and turns, and what its rotors do
    Formation mine = now_;
    for (int i = 0; i < 4; ++i) {
      this->fast(mine.uav[i], sight.own[i]);
    }
    const koopman::Error own = apart(mine, nominal.x);
    koopman::Constants   constants;
    constants << 1, unknown_.mass - model_.c.load_mass, unknown_.factor[0] - 1, unknown_.factor[1] - 1, unknown_.factor[2] - 1, unknown_.factor[3] - 1,
      unknown_.longer[0], unknown_.longer[1], unknown_.longer[2], unknown_.longer[3], unknown_.push, koopman::lift(unknown_.wind), unknown_.flap,
      unknown_.inflow, unknown_.other[0], unknown_.other[1], unknown_.other[2], unknown_.other[3], unknown_.jets;
    std::array<double, 4> pulls, planned;
    for (int i = 0; i < 4; ++i) {
      constants.segment<3>(27 + 3 * i) += koopman::Model::rotorAir(unknown_, now_.uav[i].n, unknown_.wind);
      Vec3 s, lever;
      pulls[i] = model_.tension(now_, unknown_, i, s, lever), planned[i] = model_.tension(nominal.x, {}, i, s, lever);
    }
    this->leaveOut(constants);
    // There are gains for a few stiffnesses of the cables; between two of them both count. For the gains of one, a cable that is stiffer or
    // softer is one of another length.
    // And there are firm ones and soft ones: these count while the load's estimator is silent.
    const double place = std::clamp(knobs_.stiff * unknown_.stiff / kStiffer, 0.0, static_cast<double>(kStiffnesses - 1) - 1e-9);
    const int    first = static_cast<int>(place);
    // A cable that hangs for longer than any jerk lasts is no more: then each flies its own part of the plan and pulls as it was
    // planned to, whatever the load does; no gain here is made for three.
    for (int i = 0; i < 4; ++i) {
      hangs_[i] = pulls[i] > 0.3 || sight.time < start_ ? std::max(0.0, hangs_[i] - 10 * kTick) : hangs_[i] + kTick;
    }
    bool torn = std::ranges::max(hangs_) > knobs_.torn && std::ranges::min(hangs_) == 0.0;
    for (int i = 0; i < 4; ++i) {
      if (observer_.gone(i)) {
        torn = true, hangs_[i] = 1e3, constants[6 + i] = 0;
      }
    }
    torn_ += kTick / 0.1 * ((torn ? 1.0 : 0.0) - torn_);
    soft_ += knobs_.soft * kTick * ((observer_.alone() > 0.02 ? 1.0 : 0.0) - soft_) / (observer_.alone() > 0.02 ? 0.1 : 1.0);
    Eigen::Matrix<float, koopman::kU, koopman::kX> k = Eigen::Matrix<float, koopman::kU, koopman::kX>::Zero();
    Eigen::Matrix<float, koopman::kU, 1>           base = Eigen::Matrix<float, koopman::kU, 1>::Zero();
    for (int j = 0; j < 4; ++j) {
      const koopman::Tables& table = (*tables_)[static_cast<size_t>(first + j % 2 + (j < 2 ? 0 : kStiffnesses))];
      const float            weight = static_cast<float>((j % 2 == 0 ? 1 - (place - first) : place - first) * (j < 2 ? 1 - soft_ : soft_));
      if (weight < 1e-3F) {
        continue;
      }
      koopman::Constants     here = constants;
      for (int i = 0; i < 4; ++i) {
        here[6 + i] += pulls[i] * (1 / (std::exp(unknown_.stiff) * model_.stiffness) - 1 / table.model.stiffness) +
                       planned[i] * (1 / table.model.stiffness - 1 / model_.stiffness);
      }
      k += weight * table.between(table.k, knobs_.one_gain > 0 ? table.row(1e9) : row);
      base += weight * (table.between(table.kp, row) * here.cast<float>());
    }
    if (knobs_.taut > 0) {  // left out as it stands: see the notes on what it does to a flight
      const koopman::Tables& table = (*tables_)[static_cast<size_t>(std::lround(place)) + (soft_ > 0.5 ? kStiffnesses : 0)];
      koopman::Constants     here = constants;
      for (int i = 0; i < 4; ++i) {
        here[6 + i] += pulls[i] * (1 / (std::exp(unknown_.stiff) * model_.stiffness) - 1 / table.model.stiffness) +
                       planned[i] * (1 / table.model.stiffness - 1 / model_.stiffness);
      }
      base -= this->keepTaut(table.horizons[static_cast<size_t>(std::clamp(row, 0.0, static_cast<double>(table.horizons.size() - 1)))],
                             common.cast<float>(), here.cast<float>());
    }
    base += k * common.cast<float>();
    for (int i = 0; i < 4; ++i) {
      const int                         at = koopman::of(i, 6);
      const Eigen::Matrix<float, 10, 1> newer = (own - common).segment<10>(at).cast<float>();
      const Eigen::Vector4d             by = (base.segment<4>(4 * i) + k.block<4, 10>(4 * i, at) * newer).cast<double>();
      const koopman::Body &             is = mine.uav[i], &should = nominal.x.uav[i];
      // Read the torque that the gain asks for as one that turns the aircraft towards a tilt: then the tilt can be kept within bounds
      // and a large turn be taken the short way. Within the bounds and for small turns nothing changes.
      const Eigen::Matrix3d stiff = k.block<3, 3>(4 * i, at).cast<double>();
      const double          a = std::max(0.5 * stiff.trace(), 1.0);
      const Vec3            damping = (k.block<3, 6>(4 * i, at + 3) * own.segment<6>(at + 3).cast<float>()).cast<double>();
      const Vec3            demand = by.head<3>() - stiff * own.segment<3>(at) - damping;
      Vec3                  up = turnBy(-demand / a) * should.n;
      double                thrust = nominal.u.f[i] - by[3];
      const bool            near = demand.norm() < knobs_.near * a;
      Vec3                  s, lever;
      const double          pull = model_.tension(mine, unknown_, i, s, lever);
      taut_[i] += kTick / 0.03 * ((pull > 0.3 ? 1.0 : 0.0) - taut_[i]);
      const double led = taut_[i] * (1 - torn_);  // by the gains
      if (led < 0.95) {
        // A slack cable: the gains of a taut one would throw the aircraft about. It goes with the load, and away from it as hard
        // as the cable should pull, so that it gets taut again.
        Vec3         along, unused;
        const double planned = model_.tension(nominal.x, {}, i, along, unused);
        const double with = (1 - torn_) * knobs_.with, tight = hangs_[i] > knobs_.torn ? 0.0 : torn_ + (1 - torn_) * knobs_.tight;
        const Vec3   aside = own.segment<3>(koopman::of(i)) - with * common.segment<3>(0);
        const Vec3   drift = own.segment<3>(koopman::of(i, 3)) - with * common.segment<3>(3);
        Vec3         force = should.f * should.n + (1 - tight) * planned * along - model_.c.uav_mass * (knobs_.kp * aside + knobs_.kv * drift);
        force.z() = std::max(force.z(), 12.0);
        up = (led * up + (1 - led) * force.normalized()).normalized();
        thrust = led * thrust + (1 - led) * force.dot(is.n);
      }
      const double steepest = std::min(knobs_.steepest, std::acos(std::clamp(should.n.z(), -1.0, 1.0)) + knobs_.over);
      const bool   over = std::acos(std::clamp(up.z(), -1.0, 1.0)) > steepest;
      if (over) {
        up = std::sin(steepest) * Vec3(up.x(), up.y(), 0).normalized() + std::cos(steepest) * Vec3::UnitZ();
      }
      if (near && !over && led >= 0.95) {
        command.m[i] = nominal.u.m[i] - by.head<3>();
      } else {
        const Vec3   axis = up.cross(is.n);
        const double sine = axis.norm();
        command.m[i] = nominal.u.m[i] - damping - a * (sine > 1e-9 ? std::atan2(sine, up.dot(is.n)) / sine : 1.0) * axis;
      }
      command.f[i] = thrust;
      thrusts[i] = this->rotors(command, i, sight.own[i], is);
    }
    said_[turn_] = command;
    turn_ = (turn_ + 1) % kMemory;
    return thrusts;
  }

  const Formation& believed() const
  {
    return now_;
  }
  const koopman::Unknown& unknown() const
  {
    return observer_.o;
  }

protected:
  static constexpr double kTick = 0.001;
  static constexpr int    kMemory = 64;

  using Set = std::vector<koopman::Tables>;
  static constexpr int    kStiffnesses = 3;
  static constexpr double kStiffer = 1.1;  ///< in the logarithm, from one set of gains to the next

  static std::shared_ptr<const Set> tablesFor(const Vehicle& vehicle, const Plan& plan, const koopman::Profile& profile)
  {
    static std::map<std::vector<double>, std::shared_ptr<const Set>> made;
    static std::mutex                                                lock;
    const std::lock_guard                                            guard(lock);
    const State         middle = plan.state(plan.duration() * 0.4);
    std::vector<double> key(middle.data(), middle.data() + middle.size());
    key.push_back(plan.duration());
    auto& entry = made[key];
    if (!entry) {
      std::string what;  // the gains depend on the plan, on what is set and on this code
      for (double v : key) {
        what += std::to_string(v) + ",";
      }
      for (char** set = environ; *set != nullptr; ++set) {
        what += std::string_view(*set).starts_with("K_") ? std::string(*set) + "," : "";
      }
      for (const Vec3& f : profile.force) {
        what += std::to_string(f.sum()) + ",";
      }
      what += koopman::kMade;
      const std::string folder = std::filesystem::path(CACHE_FOLDER).lexically_normal().string() + "/";
      std::filesystem::create_directories(folder);
      Set set;
      for (int j = 0; j < 2 * kStiffnesses; ++j) {
        const bool   soft = j >= kStiffnesses;
        const double stiffness = koopman::knob("K_STIFFNESS", 700) * std::exp(kStiffer * (j % kStiffnesses));
        set.emplace_back(vehicle, plan, stiffness, soft ? koopman::Weights::soft() : koopman::Weights(), profile,
                         folder + std::to_string(std::hash<std::string>{}(what + std::to_string(stiffness) + (soft ? "soft" : "firm"))));
      }
      entry = std::make_shared<const Set>(std::move(set));
    }
    return entry;
  }

  /// Direction, turning, torque and thrust of an aircraft, from its own sensors.
  void fast(koopman::Body& b, const Aircraft& a) const
  {
    const Eigen::Quaterniond& q = a.state.attitude;
    Rotors                    given;
    for (int r = 0; r < 4; ++r) {
      given[r] = model_.c.thrustOf(a.felt.rotor_speeds[r]);
    }
    const Eigen::Vector4d w = wrench(model_.c, given);
    b.n = q * Vec3::UnitZ();
    b.w = q * Vec3(a.state.rate.x(), a.state.rate.y(), 0);
    b.m = q * Vec3(w[1], w[2], 0);
    b.f = w[0];
  }

  void observe(const Sight& sight)
  {
    const bool fresh = sight.formation_time > formation_time_ + 1e-9 && sight.formation.head<13>().squaredNorm() > 0.1;
    if (fresh) {
      wire_ = std::min(wire_, std::max(0.0, sight.time - sight.formation_time));
      formation_time_ = sight.formation_time;
    }
    if (!stamp_ && !fresh) {
      return;
    }
    const double t = stamp_ ? sight.time - wire_ : sight.formation_time;
    if (!stamp_) {
      observer_.begin(model_, tables_->front().at(t - start_).x);
    } else {
      const int n = std::clamp(static_cast<int>(std::lround((t - *stamp_) / kTick)), 0, 20);
      const int behind = std::clamp(static_cast<int>(std::lround((sight.time - *stamp_) / kTick)), 0, kMemory - 1);
      for (int j = 0; j < n; ++j) {
        observer_.move(said_[(turn_ - behind + j + kMemory) % kMemory], kTick, t > start_ + 1e-9, profile_.at(*stamp_ + j * kTick - start_));
      }
    }
    stamp_ = t;
    if (sight.heard[0].felt.accelerometer == last_felt_) {
      observer_.rest();
      return;  // the sensors say something new every second time
    }
    last_felt_ = sight.heard[0].felt.accelerometer;
    std::array<koopman::Body, 4> tilts;
    for (int i = 0; i < 4; ++i) {
      this->fast(tilts[i], sight.heard[i]);
    }
    observer_.hear(sight.heard, fresh ? &sight.formation : nullptr, tilts);
  }

  /// The smallest correction of the commands with which no cable gets slack within the next 0.4 s. In its dual form each tension ahead has a
  /// price; 40 of them, however many states there are.
  Eigen::Matrix<float, koopman::kU, 1> keepTaut(const koopman::Horizon& h, const Eigen::Matrix<float, koopman::kX, 1>& error,
                                                const Eigen::Matrix<float, koopman::kP, 1>& constants)
  {
    constexpr int                    rows = koopman::Horizon::kRows;
    foreseen_ = h.ahead + h.by_error * error + h.by_constant * constants;
    Eigen::Matrix<float, rows, 1>    lack = -foreseen_;
    lack.array() += static_cast<float>(knobs_.taut);
    lack = lack.cwiseMin(static_cast<float>(knobs_.lack));
    const float soft = static_cast<float>(1 / knobs_.price);
    Eigen::Matrix<float, rows, 1> slope = lack - h.by_price * prices_;  // what is still missing
    sweeps_ = 0;
    if (lack.maxCoeff() <= 0) {
      prices_.setZero();
      return Eigen::Matrix<float, koopman::kU, 1>::Zero();
    }
    for (float change = 1; change > 1e-3F && sweeps_ < 40; ++sweeps_) {
      change = 0;
      for (int j = 0; j < rows; ++j) {
        const float stiff = h.by_price(j, j) + soft, before = prices_[j];
        const float after = std::max(0.0F, before + (slope[j] - soft * before) / stiff);
        if (after != before) {
          prices_[j] = after;
          slope.noalias() -= (after - before) * h.by_price.col(j);
          change = std::max(change, std::abs(after - before) * stiff);
        }
      }
    }
    return h.first * prices_;
  }

  /// For comparisons: parts of what is known are kept from the gains.
  void leaveOut(koopman::Constants& c) const
  {
    if (knobs_.know == 0) {
      c.tail<koopman::kP - 1>().setZero();
    }
    if (knobs_.air == 0) {
      c.segment<14>(25).setZero();
    }
  }

  Rotors rotors(koopman::Command& u, int i, const Aircraft& own, const koopman::Body& b) const
  {
    const Eigen::Quaterniond back = own.state.attitude.conjugate();
    const Vec3               up = b.n, nose = own.state.attitude * Vec3::UnitX(), rate = own.state.rate;
    u.f[i] = std::clamp(u.f[i], 10.0, 105.0);
    Vec3 torque = back * u.m[i] + rate.cross(model_.c.uav_inertia.cwiseProduct(rate));
    // the nose as the controllers of main hold it: hardly
    const double level = std::clamp((up.z() - 0.87) / 0.07, 0.0, 1.0);
    const double heading = -4.0 * level * std::atan2(nose.y(), nose.x()) - 4.0 * rate.z();
    torque.z() = std::clamp(model_.c.uav_inertia.z() * heading, -0.1, 0.1);
    const Rotors wanted = allocate(model_.c, u.f[i], torque);
    Rotors       given;
    for (int r = 0; r < 4; ++r) {
      // the speed that makes the thrust go to what is wanted as a first-order lag: the thrust is not linear in the speed
      const double speed = std::max(own.felt.rotor_speeds[r], 60.0), command = 0.5 * (speed + std::pow(model_.c.speedOf(wanted[r]), 2) / speed);
      given[r] = knobs_.lag > 0 ? std::min(model_.c.thrustOf(command), model_.c.rotor_max) : wanted[r];
    }
    const Eigen::Vector4d got = wrench(model_.c, wanted);
    u.f[i] = got[0], u.m[i] = own.state.attitude * Vec3(got[1], got[2], 0);
    return given;
  }

  std::shared_ptr<const Set>             tables_;
  koopman::Model                         model_;
  double                                 start_{0};
  std::optional<double>                  stamp_;    ///< of what the observer knows
  double                                 wire_{1.0}, formation_time_{-1e9};
  Vec3                                   last_felt_{Vec3::Zero()};
  koopman::Observer                      observer_;
  Formation                              now_;
  koopman::Profile                       profile_;
  struct
  {
    double taut = koopman::knob("Q_TAUT", 0), price = koopman::knob("Q_PRICE", 100), lack = koopman::knob("Q_LACK", 8);
    double torn = koopman::knob("L_TORN", 0.8);
    double tight = koopman::knob("L_TIGHT", 1.5), near = koopman::knob("L_NEAR", 0.3), with = koopman::knob("L_WITH", 0.2), kp = koopman::knob("L_KP", 8), kv = koopman::knob("L_KV", 5);
    double know = koopman::knob("A_KNOW", 1), air = koopman::knob("A_AIR", 1), stiff = koopman::knob("A_STIFF", 1), soft = koopman::knob("A_SOFT", 1);
    double lag = koopman::knob("A_LAG", 1), one_gain = koopman::knob("A_ONE_GAIN", 0);
    double steepest = koopman::knob("L_STEEPEST", 1.4), over = koopman::knob("L_OVER", 0.7);
  } knobs_;
  std::array<double, 4>                  taut_{1, 1, 1, 1}, hangs_{};  ///< hangs_: s, for how long a cable has
  double                                 soft_{0}, torn_{0};
  Eigen::Matrix<float, koopman::Horizon::kRows, 1> prices_{Eigen::Matrix<float, koopman::Horizon::kRows, 1>::Zero()},
    foreseen_{Eigen::Matrix<float, koopman::Horizon::kRows, 1>::Zero()};
  int                                    sweeps_{0};
  std::array<koopman::Command, kMemory>  said_{};
  int                                    turn_{0};
};

}  // namespace slung_load::lab
