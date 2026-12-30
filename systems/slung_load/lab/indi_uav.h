#pragma once

/// @file
/// UavIndi: takes one aircraft along a motion at 1 kHz, by what it feels rather than by what a model says.
///
/// - Its accelerometer, less the thrust of its counted rotors, is the pull of its cable: a load cell that no lie can reach.
/// - The hook is on the z of the body, where the rotors give no sideways force. So the sideways part of the accelerometer is, times
///   mass and lever, the very torque with which the cable turns the aircraft: it is taken away without a derivative of the gyro.
/// - The rotors' speeds are counted and their lag is known, so a command beyond the wanted speed gets them there in kRotor, not 30 ms.

#include "law.h"

#include <algorithm>
#include <cstdlib>

namespace slung_load::lab {

/// A gain that can be set from outside while it is looked for: INDI_<name>. What is written in the code is what flies otherwise.
inline double knob(const char* name, double value)
{
  const char* set = std::getenv((std::string("INDI_") + name).c_str());
  return set ? std::atof(set) : value;
}

struct IndiGains
{
  double position{knob("KP", 8)}, velocity{knob("KV", 5)};        ///< 1/s^2, 1/s
  double tilt{knob("KR", 500)}, tilt_rate{knob("KW", 40)};          ///< 1/s^2, 1/s
  double heading{4}, heading_rate{4};
  double rotor{knob("ROTOR", 0.006)};     ///< s, in which the rotors get to their wanted speed
  double across{knob("ACROSS", 1)};       ///< of the felt pull across the cable, that is taken away
  double along{knob("ALONG", 0)};         ///< and along it: the aircraft gives way there
  double torque{knob("TORQUE", 1)};       ///< the cable's torque from the accelerometer (1) or from the wanted pull (0)
  double jerk{knob("JERK", 1)};           ///< the turn that the feedback asks for is told to the attitude
  double surprise{0};                     ///< s, over which that part of the pull is smoothed that nobody planned. In a stiff cable the pull answers the
                                          ///< thrust at once, so that taking it away is an integrator with this time: faster than the aircraft tilts it swings up
  bool   learn{true};                     ///< how strong the rotors are and what the air does, from the load cell
  bool   incremental{false};              ///< torque from what the rotors give now and the derivative of the gyro, as INDI has it, not from a model
  double gyro{knob("GYRO", 0.008)};       ///< s, of each of the two filters over that derivative and that torque
  double feel{knob("FEEL", 0.004)};       ///< s, over which the pull is smoothed
};

class UavIndi
{
public:
  UavIndi(const Vehicle& vehicle, const IndiGains& gains) : v_(vehicle), g_(gains)
  {
    if (!g_.learn) {
      push_.segment<2>(1).setZero();
    }
  }

  const Vec3& pull() const { return pull_; }             ///< N, world: what is felt of the cable
  double factor() const { return push_[0]; }
  const UavState& state() const { return x_; }
  Vec3 acceleration() const { return acceleration_; }  ///< m/s^2, world, measured

  /// What it feels, once every step. @p along is the direction of the cable, down to the load, and @p wind the wind, as far as they are known.
  void feel(double time, const Aircraft& a, const Vec3& along, const Vec3& wind = Vec3::Zero())
  {
    const double dt = time_ ? std::clamp(time - *time_, 0.0, 0.02) : 0.0;
    time_ = time;
    const bool fresh = (a.felt.accelerometer - acc_).squaredNorm() > 0;
    if (!fresh) {  // the sensors are sampled every other step: in between it is moved on with the last sample
      const Vec3 acceleration = x_.attitude * acc_ - Vec3(0, 0, v_.gravity);
      x_.position += dt * x_.velocity + dt * dt / 2 * acceleration;
      x_.velocity += dt * acceleration;
      x_.attitude = (x_.attitude * turn(dt * x_.rate)).normalized();
      for (int r = 0; r < 4; ++r) {
        speed_[r] = sent_[r] + (speed_[r] - sent_[r]) * std::exp(-dt / v_.rotor_lag);
      }
      return;
    }
    if (g_.incremental) {  // both through the same two filters, so that they are of the same time
      Rotors gives;
      for (int r = 0; r < 4; ++r) {
        gives[r] = v_.thrustOf(a.felt.rotor_speeds[r]);
      }
      const Vec3   spinning = turned_ ? Vec3((a.state.rate - x_measured_) / 0.002) : Vec3(Vec3::Zero()), torque = wrench(v_, gives).tail<3>();
      const double share = 1 - std::exp(-0.002 / g_.gyro);
      spin_[0] += share * (spinning - spin_[0]), spin_[1] += share * (spin_[0] - spin_[1]);
      gives_[0] += share * (torque - gives_[0]), gives_[1] += share * (gives_[0] - gives_[1]);
      x_measured_ = a.state.rate, turned_ = true;
    }
    x_ = a.state, acc_ = a.felt.accelerometer, speed_ = a.felt.rotor_speeds;
    double thrust = 0, turning = 0;
    for (double speed : speed_) {
      thrust += v_.thrustOf(speed), turning += speed / v_.speedOf(v_.uav_mass * v_.gravity / 4);
    }
    // Of the air it is known how it pushes, but not how much: a rotor gives less when it flies along its axis and drags in its plane, and there is a wind.
    const Eigen::Quaterniond to_body = x_.attitude.conjugate();
    const Vec3 through = -(to_body * x_.velocity), rest = v_.uav_mass * acc_ - to_body * v_.drag(v_.uav_area, x_.velocity, wind);
    Eigen::Matrix<double, 3, 6> of = Eigen::Matrix<double, 3, 6>::Zero();  // the factor of the rotors, their loss, their drag and a steady push give this force
    of(2, 0) = thrust, of(2, 1) = turning * through.z(), of.col(2).head<2>() = through.head<2>(), of.rightCols<3>() = to_body.toRotationMatrix();
    if (g_.learn && a.tension && thrust > 10) {
      // All are learnt from the load cell, as long as it says nothing that they cannot explain. Across the thrust a lie shows best: there
      // only the cable pulls.
      const Vec3            s = to_body * along, off = rest - *a.tension * s - of * push_;
      const Eigen::Matrix3d known = of * unsure_ * of.transpose();
      // What the air does that is not known comes and goes with the speed; a cell that begins to lie does so at once.
      off_ += 0.03 * (std::clamp(off.dot(s), -10.0, 10.0) - off_);
      if (std::abs(off_ - usual_) > kJump || std::abs(off_) > kOffMost) {
        agrees_ = 0.0;
      } else {
        agrees_ += 0.002, usual_ += 0.002 / kUsual * (off_ - usual_);
      }
      if (this->agrees() && !this->pushed()) {  // the errors of one sample are those of the next, for some tenths of a second: it counts for little
        const Eigen::Matrix3d             sum = known + 100 * Eigen::Vector3d(1.0, 1.0, 0.4).cwiseAbs2().asDiagonal().toDenseMatrix();
        const Eigen::Matrix<double, 6, 3> gain = sum.ldlt().solve(of * unsure_).transpose();
        push_ += gain * off;
        push_.head<3>() = push_.head<3>().cwiseMax(Vec3(0.8, 0, 0)).cwiseMin(Vec3(1.2, 0.8, 2.0));
        unsure_ = (Unsure::Identity() - gain * of) * unsure_;
        unsure_ = 0.5 * (unsure_ + unsure_.transpose().eval());
        unsure_.diagonal() += 0.002 * walks();
      }
    } else {
      agrees_ = 0;
    }
    const Vec3 steady = push_.tail<3>();
    loss_ = of(2, 1) * push_[1];
    aside_ = Vec3(through.x(), through.y(), 0) * push_[2] + to_body * (steady + v_.drag(v_.uav_area, x_.velocity, wind));
    const Vec3 felt = x_.attitude * (rest - of * push_);
    // A cable pulls along itself. What is felt across it is a push on the aircraft, and as long as there is one nobody can tell the pull from it.
    pushed_ += 0.2 * ((felt - felt.dot(along) * along).norm() - pushed_);
    // A push along the cable looks like a cable that pulls, and the cell that says otherwise like a liar. But the one that lies is the one that jumps:
    // that is judged once, when the two part.
    const double along_now = felt.dot(along);
    quick_ += 0.2 * (along_now - quick_);
    if (agrees_ > 0.05) {
      before_ += 0.002 / 0.15 * (along_now - before_), parted_ = 0.0, shoved_ = std::max(0.0, shoved_ - 0.02);
    } else if ((parted_ += 0.002) < 0.06 && std::abs(quick_ - before_) > kShove) {
      shoved_ = 1.0;
    } else {
      shoved_ = std::max(0.0, shoved_ - 0.002);  // no knock lasts for ever
    }
    const double part = pull_.squaredNorm() == 0 ? 1.0 : 1 - std::exp(-0.002 / g_.feel);
    pull_ += part * (felt - pull_);
    acceleration_ += part * (x_.attitude * acc_ - Vec3(0, 0, v_.gravity) - acceleration_);
  }

  /// N, world: what the air does to the aircraft beside its rotors' loss, as far as it is known.
  Vec3 air() const { return x_.attitude * aside_; }
  /// Something pushes it that is no cable.
  bool pushed() const { return shoved_ > 0.0 || pushed_ > 0.12 * pull_.norm() + 3.0; }
  /// Whether the load cell, if there is one, fits what is felt.
  double agreement() const { return off_; }
  Vec3 rotors() const { return push_.head<3>(); }
  Vec3 steady() const { return push_.tail<3>(); }
  bool agrees() const { return agrees_ > 0.5; }

  /// Along a path of its own.
  Rotors step(const Motion& want)
  {
    const Vec3 ep = want.centre - x_.position, ev = want.velocity - x_.velocity;
    return this->step(want, want.pull, g_.position * ep + g_.velocity * ev,
                      g_.position * ev + g_.velocity * (want.acceleration - acceleration_));
  }

  /// The motion @p want with @p more acceleration, which changes at @p rate_of_more, against the pull @p pull.
  /// Along the cable it counts on that pull and so gives way (but not by the part @p stand), for four aircraft on one load would fight each other;
  /// across it nobody else pulls, and all that is felt is taken away.
  Rotors step(const Motion& want, const Vec3& pull, const Vec3& more, const Vec3& rate_of_more, const Vec3& bend_of_more = Vec3::Zero(),
              double stand = 0)
  {
    const Eigen::Quaterniond to_body = x_.attitude.conjugate();
    const Vec3               up = x_.attitude * Vec3::UnitZ(), gravity(0, 0, v_.gravity);
    const double size_pull = pull.norm();
    const Vec3   s = size_pull > 1e-3 ? Vec3(pull / size_pull) : Vec3(-Vec3::UnitZ());
    if (g_.surprise > 0) {
      surprise_ += (1 - std::exp(-0.001 / g_.surprise)) * (pull_ - pull - surprise_);
    } else {
      surprise_ = pull_ - pull;
    }
    const Vec3   surprise = surprise_, lengthwise = s.dot(surprise) * s;
    Vec3 force = v_.uav_mass * (want.acceleration + more + gravity) - pull - air() -
                 g_.across * (surprise - lengthwise) - std::max(g_.along, stand) * lengthwise;
    bool free = true;
    if (force.z() < kUpLeast) {
      force.z() = kUpLeast, free = false;
    }
    if (const double aside = force.head<2>().norm(); aside > kAsideMost * force.z()) {
      force.head<2>() *= kAsideMost * force.z() / aside, free = false;
    }
    const double size = force.norm();
    const Vec3   up_wanted = force / size;
    Vec3         rate = want.rate, spin_wanted = want.spin_up;
    if (free) {
      rate += g_.jerk * v_.uav_mass / size * up_wanted.cross(rate_of_more);
      spin_wanted += g_.jerk * v_.uav_mass / size * up_wanted.cross(bend_of_more);
    }

    const Vec3   axis = up.cross(up_wanted);
    const double sine = axis.norm();
    const Vec3   error = sine > 1e-9 ? Vec3(std::atan2(sine, up.dot(up_wanted)) / sine * (to_body * axis)) : Vec3::Zero();
    Vec3         spin_up = g_.tilt * error + g_.tilt_rate * (to_body * rate - x_.rate) + to_body * spin_wanted;
    spin_up.z() = 0;

    const Vec3 sideways = v_.uav_mass * Vec3(acc_.x(), acc_.y(), 0) - Vec3(aside_.x(), aside_.y(), 0);
    const Vec3 cable = g_.torque * v_.uav_hook.cross(sideways) + (1 - g_.torque) * v_.uav_hook.cross(to_body * pull);
    Vec3       torque = v_.uav_inertia.cwiseProduct(spin_up) + x_.rate.cross(v_.uav_inertia.cwiseProduct(x_.rate)) - cable;
    if (g_.incremental) {
      torque = gives_[1] + v_.uav_inertia.cwiseProduct(spin_up - spin_[1]);
    }
    const Vec3   nose = x_.attitude * Vec3::UnitX();
    const double level = std::clamp((up.z() - 0.87) / 0.07, 0.0, 1.0);
    const double heading = -g_.heading * level * std::atan2(nose.y(), nose.x()) - g_.heading_rate * x_.rate.z();
    torque.z() = std::clamp(v_.uav_inertia.z() * heading, -0.1, 0.1);
    return lead(allocate(v_, (force.dot(up) - loss_) / push_[0], torque / push_[0]));
  }

private:
  static constexpr double kUpLeast = 10.0, kAsideMost = 5.67;  // as in UavController: never over 80 degrees

  static Eigen::Quaterniond turn(const Vec3& by) { return turnBy(by); }

  /// The commands with which the rotors have, after the time g_.rotor, come as near to the wanted thrusts as 63 %.
  Rotors lead(const Rotors& wanted)
  {
    Rotors result;
    const double gain = (1 - std::exp(-0.001 / g_.rotor)) / (1 - std::exp(-0.001 / v_.rotor_lag));
    for (int r = 0; r < 4; ++r) {
      sent_[r] = std::clamp(speed_[r] + gain * (v_.speedOf(wanted[r]) - speed_[r]), 0.0, v_.rotor_speed_max);
      result[r] = v_.thrustOf(sent_[r]);
    }
    return result;
  }

  Vehicle               v_;
  IndiGains             g_;
  std::optional<double> time_;
  Vec3                  surprise_{Vec3::Zero()};
  bool                  turned_{false};
  Vec3                  x_measured_{Vec3::Zero()};
  std::array<Vec3, 2>   spin_{Vec3::Zero(), Vec3::Zero()}, gives_{Vec3::Zero(), Vec3::Zero()};
  UavState              x_{};
  Vec3                  acc_{Vec3::Zero()}, pull_{Vec3::Zero()}, acceleration_{Vec3::Zero()};
  Rotors                speed_{}, sent_{};
  using Pushes = Eigen::Matrix<double, 6, 1>;
  using Unsure = Eigen::Matrix<double, 6, 6>;
  static Pushes walks() { return (Pushes() << 4e-6, 1e-5, 1e-4, Vec3::Constant(0.1)).finished(); }  ///< per second

  /// The rotors' factor; N per m/s that one loses along its axis; N per m/s that they drag across it; N, world, of a steady push.
  Pushes push_{(Pushes() << 1, 0.2, 0.4, Vec3::Zero()).finished()};
  Unsure unsure_{(Pushes() << 0.05 * 0.05, 0.2 * 0.2, 0.4 * 0.4, Vec3::Constant(0.5 * 0.5)).finished().asDiagonal()};
  double                quick_{0}, before_{0}, parted_{0}, shoved_{0};  ///< N, N, s, s: the push along the cable, now and before; since when cell and feeling part; for how long a shove is believed in
  double                usual_{0}, off_{0}, loss_{0}, pushed_{0};
  Vec3                  aside_{Vec3::Zero()};
  double                agrees_{1};  ///< s, for which the load cell has fitted what is felt
  static constexpr double kJump = 1.8, kOffMost = 5.0;  // N, by which an honest cell is suddenly off, and at all
  static constexpr double kShove = 8.0;                 // N
  static constexpr double kUsual = 0.7;                 // s, over which that is usual
};

}  // namespace slung_load::lab
