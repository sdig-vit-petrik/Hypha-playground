#pragma once

/// @file
/// Observer: where the load and the aircraft are and what no file knows, from what all of them say. A Kalman filter whose slopes follow the
/// state it is in, so that a slack cable tells it nothing and pulls at nothing. The tilt of the aircraft is taken as they say it.

#include "koopman_tables.h"
#include "law.h"

namespace slung_load::lab::koopman {

class Observer
{
public:
  static constexpr int    kN = 67;  ///< load p v turn rate; aircraft p v; wind, mass, factors, longer, push, stiffness, air of the rotors, others, jets
  static constexpr double kEpoch = 0.002, kGone = 10.0;  ///< kGone: m that a cable is longer that is torn
  using Cov = Eigen::Matrix<double, kN, kN>;

  Formation x;
  Unknown   o;

  void begin(const Model& model, const Formation& at)
  {
    model_ = model, x = at, o = {}, o.mass = model.c.load_mass, o.jets = knob("O_JETS", 0), turn_ = 0, free_ = false;
    lies_.fill(false), off_.fill(0.0), honest_.fill(0.0), jerk_.fill(0.0), cell_.fill(5.0), smooth_.fill(5.0), missing_.fill(0.0), flown_ = 0, alone_ = 0, spread_ = true;
    p_.setZero();
    p_.diagonal().head<36>().setConstant(1e-3);
  }

  /// s, for which the load's estimator has been silent, or not believed.
  double alone() const { return alone_; }

  bool gone(int i) const { return o.longer[i] >= kGone; }

  /// Moves on by one step; @p free: nobody holds the load any more.
  void move(const Command& u, double dt, bool free, const Vec3& known)
  {
    if (!free) {
      return;
    }
    o.known = known;
    if (!free_) {
      free_ = true;
      auto may = p_.diagonal().segment<16>(36);
      may << wind_ * wind_, wind_ * wind_, 0.2, mass_ * mass_, factor_ * factor_, factor_ * factor_, factor_ * factor_, factor_ * factor_, longer_ * longer_, longer_ * longer_,
        longer_ * longer_, longer_ * longer_, 0.25, 0.25, 0.25, stiff_ * stiff_;
      p_(66, 66) = jets_ * jets_;
      p_.diagonal().segment<2>(52) << flap_ * flap_, inflow_ * inflow_;
    }
    // the aircraft go as their accelerometers feel it: whatever pushes them is in that
    const auto uavs = x.uav;
    model_.step(x, u, o, dt);
    for (int i = 0; i < 4; ++i) {
      x.uav[i].v = uavs[i].v + dt * felt_by_[i], x.uav[i].p = uavs[i].p + dt * (x.uav[i].v - 0.5 * dt * felt_by_[i]);
    }
  }

  /// The part of the work that can be done before the next measurement: for a step in which there is none.
  void rest()
  {
    if (!spread_) {
      this->spread();
      spread_ = true;
    }
  }

  /// What was measured at the time that x has now. @p formation: nothing when the load's estimator is silent.
  void hear(const std::array<Aircraft, 4>& heard, const State* formation, const std::array<Body, 4>& tilts)
  {
    for (int i = 0; i < 4; ++i) {
      x.uav[i].n = tilts[i].n, x.uav[i].w = tilts[i].w, x.uav[i].m = tilts[i].m, x.uav[i].f = tilts[i].f;
    }
    alone_ = formation != nullptr && std::ranges::none_of(lies_, std::identity{}) ? 0.0 : alone_ + kEpoch;
    this->rest();
    this->slopes();
    spread_ = false;
    Eigen::Matrix<double, kN, 1> e = Eigen::Matrix<double, kN, 1>::Zero();
    flown_ += free_ ? kEpoch : 0.0;
    bool honest = true;
    for (int i = 0; i < 4; ++i) {
      const Aircraft& a = heard[i];
      const Body&     b = x.uav[i];
      const Vec3      specific = a.state.attitude * a.felt.accelerometer;
      felt_by_[i] = specific - Vec3(0, 0, model_.c.gravity);
      // The accelerometer feels rotors, cable and air together: a load cell that cannot be lost, but one that knows less.
      const Vec3   rest = model_.c.uav_mass * specific - o.factor[i] * b.f * b.n - model_.c.drag(model_.c.uav_area, b.v, o.wind) -
                          Model::rotorAir(o, b.n, o.wind - b.v) - o.other[i];
      const double felt = s_[i].dot(rest);
      bool         use_cell = a.tension.has_value();
      if (use_cell && free_) {
        // what pushes the aircraft for no known cause may be this lie
        off_[i] += kEpoch / 0.05 * ((*a.tension - felt - s_[i].dot(o.other[i])) - off_[i]);
        // after a jerk of the cable the two differ, and nobody has lied
        jerk_[i] = std::max(5.0 * std::max(0.0, std::abs(*a.tension - cell_[i]) - 1.0), jerk_[i] * (1 - kEpoch / 0.3));
        cell_[i] = *a.tension;
// and while strength and air of the rotors are not known, no more can be said than what they leave open
        const Vec3 against = o.wind - b.v, axial = against.dot(b.n) * b.n;
        const std::array<int, 6>    at{40 + i, 52, 53, 36, 37, 38};
        const Vec3                  blow = blown_[i] * s_[i];
        const std::array<double, 6> slope{b.f * b.n.dot(s_[i]), s_[i].dot(against - axial), s_[i].dot(axial), blow.x(), blow.y(), blow.z()};
        double                      open = 0;
        for (int m = 0; m < 6; ++m) {
          for (int n = 0; n < 6; ++n) {
            open += slope[m] * slope[n] * p_(at[m], at[n]);
          }
        }
        const double most = lie_ + jerk_[i] + lie_more_ * std::sqrt(std::max(0.0, open));
        honest_[i] = std::abs(off_[i]) < 0.6 * most ? honest_[i] + kEpoch : 0.0;
        lies_[i] = std::abs(off_[i]) > most || (lies_[i] && honest_[i] < 0.5);
        use_cell = !lies_[i];
      }
      honest = honest && !lies_[i];
      const double doubt = 0.03 * t_[i] / std::sqrt(500.0);  // of the model of the cable, that of a hard pull is worse
      // a cable that pulls is as long as it says, also where it was thought to hang; one that hangs and should says nothing
      if (use_cell && !this->gone(i) && (t_[i] > 0 || *a.tension > 1.0)) {
        this->told(e, h_[i], *a.tension - pulls_[i], (tension_ * tension_) / kEpoch + doubt * doubt / kEpoch);
      }
      // a cable that should pull by all that is known, and does not, for longer than any error of the places lasts, is no more
      const double pulling = use_cell ? *a.tension : smooth_[i];
      missing_[i] = std::max(0.0, missing_[i] + kEpoch * (free_ && pulling < 0.7 && pulls_[i] > 1.0 ? 1.0 : -2.0));
      if (missing_[i] > torn_) {
        o.longer[i] = kGone;
      }
      smooth_[i] += kEpoch / 0.01 * (felt - smooth_[i]);
      if (free_ && !this->gone(i) && t_[i] <= 0 && smooth_[i] > 1.5) {
        // it was thought to hang, but it pulls
        if (!use_cell) {
          this->told(e, h_[i], smooth_[i] - pulls_[i], 4 * felt_ * felt_ / kEpoch);
        }
      } else if (free_) {
        const Vec3   off = rest - t_[i] * s_[i];
        const double far = std::max(1.0, off.norm() / 3.0);  // a knock is no wind
        const Vec3   against = o.wind - b.v, axial = against.dot(b.n) * b.n;
        for (int k = 0; k < 3; ++k) {
          Eigen::Matrix<double, kN, 1> row = (t_[i] > 0 ? s_[i][k] : 0.0) * h_[i];
          if (t_[i] > 0) {  // and it pulls the way it hangs
            const Vec3 across = t_[i] / model_.c.cable_length * (Vec3::Unit(k) - s_[i][k] * s_[i]);
            row.segment<3>(0) += across, row.segment<3>(6) += (x.q * model_.c.load_hooks[i]).cross(across), row.segment<3>(12 + 6 * i) -= across;
          }
          row[52] = against[k] - axial[k], row[53] = axial[k], row[54 + 3 * i + k] = 1;
          row.segment<3>(36) += (o.inflow - o.flap) * b.n[k] * b.n, row[36 + k] += o.flap;
          row[40 + i] += b.f * b.n[k];
          row.segment<3>(36) += blown_[i].col(k);
          this->told(e, row, off[k], far * far * far * far * felt_ * felt_ / kEpoch + doubt * doubt / kEpoch);
        }
      }
    }
    // the aircraft in turns, each with the weight of the times it was passed over
    const int first = turn_ % 2;
    for (int i = first; i < 4; i += 2) {
      for (int k = 0; k < 3; ++k) {
        this->told(e, 12 + 6 * i + k, heard[i].state.position[k] - x.uav[i].p[k], uav_place_, 2, 0);
        this->told(e, 15 + 6 * i + k, heard[i].state.velocity[k] - x.uav[i].v[k], uav_speed_, 2, 0);
      }
    }
    if (formation && honest) {
      const Eigen::Quaterniond q = attitude(*formation);
      const Vec3               p = part(*formation, at::position) - x.p, v = part(*formation, at::velocity) - x.v,
                 turn = rotationVector(q * x.q.conjugate()), rate = q * part(*formation, at::body_rate) - x.w;
      for (int k = 0; k < 3; ++k) {
        if (first == 0) {
          this->told(e, k, p[k], load_place_, 2, 0.05), this->told(e, 3 + k, v[k], load_speed_, 2, 0.15);
        } else {
          this->told(e, 6 + k, turn[k], load_turn_, 2, 0.05), this->told(e, 9 + k, rate[k], load_spin_, 2, 0.3);
        }
      }
    }
    this->bringUp();
    ++turn_;
    if (turn_ % 16 == 0) {
      p_ = 0.5 * (p_ + p_.transpose()).eval();
    }
    this->take(e);
  }

private:
  /// One number that depends on the states by @p row.
  void told(Eigen::Matrix<double, kN, 1>& e, const Eigen::Matrix<double, kN, 1>& row, double value, double variance)
  {
    Eigen::Matrix<double, kN, 1> ph = p_ * row;
    if (heard_ > 0) {
      ph.noalias() -= gains_.leftCols(heard_) * (columns_.leftCols(heard_).transpose() * row);
    }
    this->take(e, ph, value - row.dot(e), row.dot(ph) + variance);
  }

  /// One number that is a state itself. @p far: from where on it is believed less and less.
  void told(Eigen::Matrix<double, kN, 1>& e, int j, double value, double doubt, int turns, double far)
  {
    const double off = value - e[j];
    double       r = doubt * doubt / (kEpoch * turns);
    if (far > 0 && std::abs(off) > far) {
      r *= std::abs(off) / far;
    }
    Eigen::Matrix<double, kN, 1> column = p_.col(j);
    if (heard_ > 0) {
      column.noalias() -= gains_.leftCols(heard_) * columns_.row(j).head(heard_).transpose();
    }
    this->take(e, column, off, column[j] + r);
  }

  /// The covariance is brought up to date once for all numbers of an epoch: one product of matrices is much faster than many of vectors.
  void take(Eigen::Matrix<double, kN, 1>& e, const Eigen::Matrix<double, kN, 1>& column, double off, double variance)
  {
    columns_.col(heard_) = column;
    gains_.col(heard_) = column / variance;
    e += off / variance * column;
    ++heard_;
  }
  void bringUp()
  {
    p_.noalias() -= gains_.leftCols(heard_) * columns_.leftCols(heard_).transpose();
    heard_ = 0;
  }

  void slopes()
  {
    const Vehicle& c = model_.c;
    g_.setZero();
    const Eigen::Matrix3d r = x.q.toRotationMatrix(), inverse = r * c.load_inertia.cwiseInverse().asDiagonal() * r.transpose();
    const auto            hat = [](const Vec3& v) {
      Eigen::Matrix3d m;
      m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
      return m;
    };
    const auto air = [&](double area, const Vec3& v) {
      const Vec3   against = o.wind - v;
      const double n = std::max(against.norm(), 0.3);
      return Eigen::Matrix3d(0.5 * c.air_density * area * (n * Eigen::Matrix3d::Identity() + against * against.transpose() / n));
    };
    // rows: 0 force on the load, 3 its spin-up
    const double k = std::exp(o.stiff) * model_.stiffness;
    const Eigen::Matrix3d blow = air(c.load_area, x.v) / o.mass;
    g_.block<3, 3>(0, 3) -= blow, g_.block<3, 3>(0, 36) += blow;
    g_.block<3, 3>(0, 48).diagonal().setConstant(1 / o.mass);
    Vec3 pulled = c.drag(c.load_area, x.v, o.wind) + o.push + o.jets * o.known;
    for (int i = 0; i < 4; ++i) {
      Vec3 lever;
      t_[i] = model_.tension(x, o, i, s_[i], lever);
      const Vec3&           s = s_[i];
      const int             at = 12 + 6 * i;
      blown_[i] = air(c.uav_area, x.uav[i].v);
      h_[i].setZero();
      const double length = (x.p + lever - x.uav[i].p + c.lever() * x.uav[i].n).norm(), stretch = length - c.cable_length - o.longer[i];
      pulls_[i] = k * stretch + c.cable_damping * s.dot(x.v + x.w.cross(lever) - x.uav[i].v + c.lever() * x.uav[i].w.cross(x.uav[i].n));
      pulled -= t_[i] * s;
      // how the pull on the aircraft (the load has minus that) changes with the place, the speed, the turn and the length
      const Eigen::Matrix3d along = s * s.transpose(), turnable = hat(lever);
      const Eigen::Matrix3d place = k * along + t_[i] / length * (Eigen::Matrix3d::Identity() - along), speed = c.cable_damping * along;
      Eigen::Matrix<double, 3, 18> d;  // load p v turn rate, aircraft p v
      d << place, speed, -place * turnable, -speed * turnable, -place, -speed;
      const Eigen::Matrix<double, 3, 12> l = d.leftCols<12>();
      const Eigen::Matrix<double, 3, 6>  a = d.rightCols<6>();
      const Vec3                         slack = -k * s, stiffer = k * stretch * s;
      h_[i].head<12>() = (s.transpose() * l).transpose(), h_[i].segment<6>(at) = (s.transpose() * a).transpose(), h_[i][44 + i] = -k, h_[i][51] = k * stretch;
      if (t_[i] <= 0) {
        continue;
      }
      g_.block<3, 12>(0, 0) -= l / o.mass, g_.block<3, 6>(0, at) -= a / o.mass, g_.block<3, 1>(0, 44 + i) -= slack / o.mass, g_.block<3, 1>(0, 51) -= stiffer / o.mass;
      const Eigen::Matrix3d turning = -inverse * turnable;
      g_.block<3, 12>(3, 0) += turning * l, g_.block<3, 6>(3, at) += turning * a, g_.block<3, 1>(3, 44 + i) += turning * slack,
        g_.block<3, 1>(3, 51) += turning * stiffer;
      g_.block<3, 3>(3, 6) -= inverse * hat(t_[i] * s) * turnable;
    }
    g_.block<3, 1>(0, 66) = o.known / o.mass;
    g_.block<3, 1>(0, 39) = -pulled / (o.mass * o.mass);
  }

  /// The covariance one epoch later: only 36 rows change.
  void spread()
  {
    if (!free_) {
      p_.diagonal().head<36>().array() += 1e-6 * kEpoch;
      return;
    }
    const auto move = [&](auto&& m) {  // m + dt * slopes * m
      const Eigen::Matrix<double, 6, kN> force = g_ * m;
      for (int b = 0; b < 6; ++b) {  // load p v, load turn rate, aircraft p v
        m.template middleRows<3>(6 * b) += kEpoch * m.template middleRows<3>(6 * b + 3);
      }
      m.template middleRows<3>(3) += kEpoch * force.template topRows<3>();
      m.template middleRows<3>(9) += kEpoch * force.template bottomRows<3>();
    };
    work_ = p_;
    move(work_);
    p_ = work_.transpose();
    move(p_);
    const auto grow = [&](int at, int n, double doubt) { p_.diagonal().segment(at, n).array() += doubt * doubt * kEpoch; };
    const double all = t_[0] + t_[1] + t_[2] + t_[3], hard = 0.02 * all + 0.3 * std::max(0.0, all - 120);
    grow(3, 3, std::hypot(load_force_, 0.1 * hard)), grow(9, 3, std::hypot(load_torque_, hard));
    for (int i = 0; i < 4; ++i) {
      grow(15 + 6 * i, 3, uav_force_);
    }
    const double keep = std::exp(-kEpoch / 10.0), forget = std::exp(-kEpoch / push_time_);
    p_.middleRows<3>(36) *= keep, p_.middleCols<3>(36) *= keep, p_.middleRows<3>(48) *= forget, p_.middleCols<3>(48) *= forget;
    o.wind *= keep, o.push *= forget;
    grow(36, 2, wind_walk_), grow(38, 1, 0.2 * wind_walk_), grow(39, 1, mass_walk_), grow(40, 4, factor_walk_), grow(44, 4, longer_walk_), // without the load's estimator hardly anything tells a push from an error of the cables
    grow(48, 3, alone_ > 0.01 ? push_alone_ : push_walk_ + push_more_ * o.push.norm());
    const double lose = std::exp(-kEpoch / other_time_);
    p_.middleRows<12>(54) *= lose, p_.middleCols<12>(54) *= lose;
    grow(54, 12, other_ * std::sqrt(2 / other_time_));
    for (Vec3& f : o.other) {
      f *= lose;
    }
  }

  void take(const Eigen::Matrix<double, kN, 1>& e)
  {
    x.p += e.segment<3>(0), x.v += e.segment<3>(3), x.q = (turnBy(e.segment<3>(6)) * x.q).normalized(), x.w += e.segment<3>(9);
    for (int i = 0; i < 4; ++i) {
      x.uav[i].p += e.segment<3>(12 + 6 * i), x.uav[i].v += e.segment<3>(15 + 6 * i);
      o.factor[i] = std::clamp(o.factor[i] + e[40 + i], 0.7, 1.3), o.longer[i] = this->gone(i) ? kGone : std::clamp(o.longer[i] + e[44 + i], -0.06, 0.06);
    }
    o.wind += e.segment<3>(36), o.mass = std::clamp(o.mass + e[39], 0.5, 5.0), o.push += e.segment<3>(48);
    o.stiff = std::clamp(o.stiff + e[51], -0.6, 3.5);
    o.jets = std::clamp(o.jets + e[66], -1.0, 3.0);
    o.flap = std::clamp(o.flap + e[52], -0.5, 3.0), o.inflow = std::clamp(o.inflow + e[53], -0.5, 5.0);
    for (int i = 0; i < 4; ++i) {
      o.other[i] += e.segment<3>(54 + 3 * i);
    }
  }

  Model                                       model_;
  Cov                                         p_, work_;
  Eigen::Matrix<double, kN, 40>               gains_, columns_;  ///< of the numbers heard in this epoch, 34 at most
  int                                         heard_{0};
  Eigen::Matrix<double, 6, kN>                g_;
  std::array<Eigen::Matrix3d, 4>              blown_;
  std::array<Vec3, 4>                         felt_by_{Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};
  std::array<Eigen::Matrix<double, kN, 1>, 4> h_;
  std::array<Vec3, 4>                         s_;
  std::array<double, 4>                       t_{}, pulls_{}, off_{}, honest_{}, jerk_{}, cell_{}, smooth_{}, missing_{};
  std::array<bool, 4>                         lies_{};
  long                                        turn_{0};
  bool                                        free_{false}, spread_{true};
  double                                      flown_{0}, alone_{0};

  double uav_place_ = knob("O_UAV_PLACE", 0.015), uav_speed_ = knob("O_UAV_SPEED", 0.012), tension_ = knob("O_TENSION", 0.02), felt_ = knob("O_FELT", 0.06), stiff_ = knob("O_MAY_STIFF", 0.3), flap_ = knob("O_MAY_FLAP", 1), inflow_ = knob("O_MAY_INFLOW", 0.5),
         other_ = knob("O_OTHER", 0.5), other_time_ = knob("O_OTHER_TIME", 0.3), jets_ = knob("O_MAY_JETS", 0.5);
  double load_place_ = knob("O_LOAD_PLACE", 0.012), load_speed_ = knob("O_LOAD_SPEED", 0.012), load_turn_ = knob("O_LOAD_TURN", 0.01),
         load_spin_ = knob("O_LOAD_SPIN", 0.003);
  double load_force_ = knob("O_LOAD_FORCE", 0.1), load_torque_ = knob("O_LOAD_TORQUE", 0.3), uav_force_ = knob("O_UAV_FORCE", 0.3);
  double wind_walk_ = knob("O_WIND", 0.7), mass_walk_ = knob("O_MASS", 0.01), factor_walk_ = knob("O_FACTOR", 0.005), longer_walk_ = knob("O_LONGER", 0.001),
         push_walk_ = knob("O_PUSH", 4.0), push_time_ = knob("O_PUSH_TIME", 0.5), push_alone_ = knob("O_PUSH_ALONE", 0.5), push_more_ = knob("O_PUSH_MORE", 3);
  double wind_ = knob("O_MAY_WIND", 2.5), mass_ = knob("O_MAY_MASS", 0.25), factor_ = knob("O_MAY_FACTOR", 0.05), longer_ = knob("O_MAY_LONGER", 0.006);
  double torn_ = knob("O_TORN", 0.2);
  double lie_ = knob("O_LIE", 1.5), lie_more_ = knob("O_LIE_MORE", 5);
};

}  // namespace slung_load::lab::koopman
