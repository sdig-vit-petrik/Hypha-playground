#pragma once

/// @file
/// Ride: how the aircraft's hooks have to accelerate so that the load comes back to its plan.
///
/// With INDI below it an aircraft is a point (its hook) whose acceleration is given, a moment late, and that gives way along its cable.
/// Four such points and the load on springs between them are some 50 numbers, errors against the plan, and linear around it. The gains
/// that make the least of the errors are found once, backwards from the end of the plan (Riccati), and only looked up in flight.

#include "indi_uav.h"
#include "slung_load/error_state.h"

#include <map>
#include <memory>

namespace slung_load::lab {

class Ride
{
public:
  // The errors: load position, turn (world), velocity, body rate; hooks, their velocities, the accelerations they have; push on the load; the sum of the load's; how the given accelerations change; the sum of what the
  // cables pull against each other.
  static constexpr int kLoad = 0, kTurn = 3, kSpeed = 6, kRate = 9, kHook = 12, kHookSpeed = 24, kGiven = 36, kPush = 48, kSum = 51, kGiving = 54, kCross = 66, kErrors = 67;
  static constexpr int kAsked = 12;
  /// Four cables that nearly meet in one point can pull against each other in one way only: both of a diagonal more, both of the other less. The load
  /// does not feel it, so no error of it shows it, but it makes cables slack.
  static constexpr std::array<double, 4> kPair{1, -1, 1, -1};
  using Error = Eigen::Matrix<double, kErrors, 1>;
  using Asked = Eigen::Matrix<double, kAsked, 1>;
  using Gain = Eigen::Matrix<double, kAsked, kErrors>;

  struct Weights
  {
    double position{knob("QP", 0.01)}, turn{knob("QT", 0.1)}, velocity{knob("QV", 0.1)}, rate{knob("QW", 0.25)};  ///< that count as much as
    double hook{knob("QH", 0.1)}, hook_speed{knob("QHV", 0.3)};
    double asked{knob("RU", 0.5)};  ///< m/s^2, this
    double across{knob("WA", 24)}, along{knob("WL", 80)};  ///< 1/s, with which an acceleration comes, across the thrust and along it
    double sum{knob("QI", 0.02)};   ///< m s
    double cross{knob("QC", 0.3)};      ///< N s
    double giving{knob("QG", 12)};  ///< m/s^3: a quick turn takes torque, for which a rotor that hardly pushes has no room
    double pull{knob("QF", 3)};     ///< N, a tension beside its plan
    double stiffness{knob("STIFF", 700)};
  };

  struct Knot
  {
    Eigen::Quaterniond  turn;
    Vec3                rate;
    std::array<Vec3, 4> pull;  ///< on the aircraft
    std::array<Vec3, 4> up;    ///< of the aircraft: along it a change of thrust is quick
    std::array<double, 4> thrust;
  };

  Ride(const Vehicle& vehicle, const std::vector<Knot>& plan, double step) : v_(vehicle)
  {
    using Square = Eigen::Matrix<double, kErrors, kErrors>;
    using Input = Eigen::Matrix<double, kErrors, kAsked>;
    constexpr double kDt = 0.005;
    const int        every = static_cast<int>(std::lround(kEvery / kDt)), inside = static_cast<int>(std::lround(step / kDt));
    Error            q = Error::Zero();
    const auto       set = [&](int at, int count, double size) { q.segment(at, count).setConstant(kDt / (size * size)); };
    set(kLoad, 3, w_.position), set(kTurn, 3, w_.turn), set(kSpeed, 3, w_.velocity), set(kRate, 3, w_.rate);
    set(kSum, 3, w_.sum), set(kGiving, 12, w_.giving), set(kCross, 1, w_.cross), set(kHook, 12, w_.hook), set(kHookSpeed, 12, w_.hook_speed);
    const Eigen::Matrix<double, kAsked, kAsked> r = Eigen::Matrix<double, kAsked, kAsked>::Identity() * kDt / (w_.asked * w_.asked);

    // the tensions beside the plan, which hang on several errors
    const auto weigh = [&](const Knot& knot) {
      Square w = Square::Zero();
      w.diagonal() = q;
      for (int i = 0; i < 4; ++i) {
        Eigen::Matrix<double, 1, kErrors> row;
        for (int j = 0; j < kErrors; ++j) {
          row[j] = v_.uav_mass * knot.pull[i].normalized().dot(
            (this->derivative(knot, 1e-5 * Error::Unit(j)) - this->derivative(knot, -1e-5 * Error::Unit(j))).segment<3>(kHookSpeed + 3 * i) / 2e-5 -
            (j >= kGiven + 3 * i && j < kGiven + 3 * i + 3 ? Vec3(Vec3::Unit(j - kGiven - 3 * i)) : Vec3(Vec3::Zero())));
        }
        w += kDt / (w_.pull * w_.pull) * row.transpose() * row;
      }
      return w;
    };
    const auto cost = std::make_unique<Square>(weigh(plan.back()));

    const auto back = [&](auto& p, const Square& a, const Input& b, Gain& k) {  // one step of Riccati
      const Square pa = p * a;
      const Input  pb = p * b;
      k = (r + b.transpose() * pb).ldlt().solve(b.transpose() * pa);
      Square next = a.transpose() * (pa - pb * k);
      next += *cost;
      p = 0.5 * (next + next.transpose());
    };
    const auto p = std::make_unique<Square>(Square::Zero());
    const auto a0 = std::make_unique<Square>(), a1 = std::make_unique<Square>(), a = std::make_unique<Square>();
    const auto b = std::make_unique<Input>();
    p->diagonal() = q;
    const auto slopes = [&](const Knot& knot, Square& out) {
      for (int j = 0; j < kErrors; ++j) {
        out.col(j) = (this->derivative(knot, 1e-5 * Error::Unit(j)) - this->derivative(knot, -1e-5 * Error::Unit(j))) / 2e-5;
      }
    };
    const auto discrete = [&](const Knot& knot, const Square& slope) {
      Input in;
      for (int j = 0; j < kAsked; ++j) {
        in.col(j) = (this->derivative(knot, Error::Zero(), 1e-5 * Asked::Unit(j)) - this->derivative(knot, Error::Zero(), -1e-5 * Asked::Unit(j))) / 2e-5;
      }
      const Square h = kDt * slope, h2 = h * h, h3 = h2 * h;
      *a = Square::Identity() + h + h2 / 2 + h3 / 6 + h3 * h / 24;
      *b = kDt * (Square::Identity() + h / 2 + h2 / 6 + h3 / 24) * in;
    };
    Gain k;
    slopes(plan.back(), *a1);
    discrete(plan.back(), *a1);
    for (int n = 0; n < 1600; ++n) {
      back(*p, *a, *b, k);
    }
    const int last = static_cast<int>(plan.size()) - 1;
    gains_.resize(last * inside / every + 1);
    gains_.back() = k;
    for (int n = last * inside - 1; n >= 0; --n) {
      const int knot = n / inside;
      if ((n + 1) % inside == 0) {
        if (knot + 1 < last) {
          *a1 = *a0;
        }
        slopes(plan[knot], *a0);
        *cost = weigh(plan[knot]);
      }
      const double part = static_cast<double>(n % inside) / inside;
      discrete(plan[knot], (1 - part) * *a0 + part * *a1);
      back(*p, *a, *b, k);
      if (n % every == 0) {
        gains_[n / every] = k;
      }
    }
  }

  const Weights& weights() const { return w_; }

  /// The acceleration that is asked of aircraft @p i.
  Vec3 asks(double since_start, const Error& error, int i) const
  {
    const double place = std::clamp(since_start / kEvery, 0.0, static_cast<double>(gains_.size() - 1));
    const size_t k = std::min(static_cast<size_t>(place), gains_.size() - (gains_.size() > 1 ? 2 : 1));
    if (gains_.size() == 1) {
      return -(gains_[0].middleRows<3>(3 * i) * error);
    }
    const double part = place - static_cast<double>(k);
    return -(1 - part) * (gains_[k].middleRows<3>(3 * i) * error) - part * (gains_[k + 1].middleRows<3>(3 * i) * error);
  }

  /// An aircraft gets the acceleration asked for as this second derivative says: slowly across its thrust, which it has to turn, fast along it.
  /// It is told all three, so it does get it that way.
  Vec3 coming(const Knot& knot, int i, const Vec3& asked, const Vec3& given, const Vec3& giving) const
  {
    const Vec3& up = knot.up[i];
    const Vec3  off = asked - given;
    const double a = w_.across, l = w_.along;
    return a * a * off - 2 * a * giving + ((l * l - a * a) * off.dot(up) - 2 * (l - a) * giving.dot(up)) * up;
  }

  /// An aircraft that is to go one way tilts, and that swings its hook the other way first: by so much for an acceleration.
  Vec3 swung(const Knot& knot, int i, const Vec3& acceleration) const
  {
    const Vec3& up = knot.up[i];
    return -v_.lever() * v_.uav_mass / knot.thrust[i] * (acceleration - acceleration.dot(up) * up);
  }

private:
  static constexpr double kEvery = 0.01;  // s, between two gains

  /// How the errors change.
  Error derivative(const Knot& knot, const Error& e, const Asked& asked = Asked::Zero()) const
  {
    const Eigen::Quaterniond small = turnBy(e.segment<3>(kTurn)), turn = small * knot.turn;
    const Vec3               rate = knot.rate + e.segment<3>(kRate), before = knot.turn * knot.rate;
    Error                    d = Error::Zero();
    d.segment<3>(kLoad) = e.segment<3>(kSpeed);
    d.segment<3>(kSum) = e.segment<3>(kLoad);
    d.segment<3>(kTurn) = turn * rate - small * before;
    Vec3 force = e.segment<3>(kPush);
    Vec3 torque = -rate.cross(v_.load_inertia.cwiseProduct(rate)) + knot.rate.cross(v_.load_inertia.cwiseProduct(knot.rate));
    for (int i = 0; i < 4; ++i) {
      const Vec3   lever = v_.load_hooks[i], hook = turn * lever, hook_before = knot.turn * lever;
      const double tension = knot.pull[i].norm();
      const Vec3   s = knot.pull[i] / tension;
      const Vec3   given = e.segment<3>(kGiven + 3 * i), giving = e.segment<3>(kGiving + 3 * i);
      const Vec3   apart = e.segment<3>(kLoad) + hook - hook_before - e.segment<3>(kHook + 3 * i) - this->swung(knot, i, given);
      const Vec3   speed = e.segment<3>(kSpeed) + turn * rate.cross(lever) - knot.turn * knot.rate.cross(lever) - e.segment<3>(kHookSpeed + 3 * i) - this->swung(knot, i, giving);
      const Vec3   along = v_.cable_length * s + apart;
      const double more = w_.stiffness * (along.norm() - v_.cable_length) + v_.cable_damping * speed.dot(s);
      const Vec3   pull = (tension + more) * along.normalized();
      force -= pull - knot.pull[i];
      d[kCross] += kPair[i] / 4 * more;
      torque -= lever.cross(turn.conjugate() * pull) - lever.cross(knot.turn.conjugate() * knot.pull[i]);
      d.segment<3>(kHook + 3 * i) = e.segment<3>(kHookSpeed + 3 * i);
      d.segment<3>(kHookSpeed + 3 * i) = given + more / v_.uav_mass * s;
      d.segment<3>(kGiven + 3 * i) = giving;
      d.segment<3>(kGiving + 3 * i) = this->coming(knot, i, asked.segment<3>(3 * i), given, giving);
    }
    d.segment<3>(kSpeed) = force / v_.load_mass;
    d.segment<3>(kRate) = torque.cwiseQuotient(v_.load_inertia);
    return d;
  }

  Vehicle           v_;
  Weights           w_;
  std::vector<Gain> gains_;
};

}  // namespace slung_load::lab
