#pragma once

/// @file
/// JointFilter: the four aircraft, the load, the cables and the air in one error-state Kalman filter, fed with every sample of every sensor.
///
/// LoadFilter takes the aircraft, the cables and the load cells for exact, and a CellWatch before it takes a cell away when it does not like it. Here all
/// of them are only more or less certain. The tension of each cable is an unknown of every step anew; three things speak of it: the load cell, the aircraft
/// (what its accelerometer feels less what its rotors give) and the load (whose mass times acceleration the four pulls add up to). What the
/// file does not know is learnt: the strength of the rotors, what they lose to inflow and to drag in their plane, the cables' lengths and give, the load's mass, the
/// wind, the slow errors of fixes, ranges and cells. When the three no longer agree, a test says which one error explains it best - a cell
/// that lies, something that pushes the load, or something that pushes an aircraft - and that one is made uncertain, no more. Nothing is ever switched off, so
/// a formation is given as long as anything is heard, and `deviation()` says how good it is.
///
/// 132 errors, but the slopes are written out and sparse. No allocation in step().

#include "slung_load/error_state.h"
#include "slung_load/measurements.h"
#include "slung_load/uav_controller.h"

#include "law.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <optional>
#include <utility>

#ifdef JOINT_STAGES
#include <ctime>
#include <map>
#include <string>
#include <vector>
#endif

namespace slung_load::lab {

#ifdef JOINT_STAGES
/// For whole_speed only: the processor time of each stage, us.
inline std::map<std::string, std::vector<double>>& stages()
{
  static std::map<std::string, std::vector<double>> all;
  return all;
}
class Stage
{
public:
  explicit Stage(const char* name) : name_(name), from_(now()) {}
  ~Stage() { stages()[name_].push_back(now() - from_); }

private:
  static double now()
  {
    timespec t{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
    return 1e6 * static_cast<double>(t.tv_sec) + 1e-3 * static_cast<double>(t.tv_nsec);
  }
  const char* name_;
  double      from_;
};
#define JOINT_STAGE(name) const Stage stage(name)
#else
#define JOINT_STAGE(name)
#endif

/// What is heard at one time. What is missing was not measured or did not arrive.
struct Tick
{
  struct FromAircraft
  {
    std::optional<Imu>    imu;
    std::optional<Rotors> rotor_speeds;
    std::optional<Fix>    fix;
    std::optional<double> cell, range;
  };
  double                        time{0};
  std::array<FromAircraft, 4>   aircraft;
  std::optional<Imu>            load;
};

/// Deviations at the start, and how fast things change. 0 for a deviation: that error is taken not to exist.
struct JointTuning
{
  double wander{0.015}, wander_time{20.0};       ///< m, s: the slow error of the fixes
  double thrust{0.04};                           ///< of the rotors' strength
  double inflow{0.25}, rotor_drag{0.6};          ///< N s/m: of a rotor along its axis at the speed of hover, of an aircraft across it; both from 0
  double give{0.6e-3}, give_mean{1.1e-3};        ///< m/N, of a cable
  double length{0.006}, range_off{0.02};         ///< m
  double mass{0.3};                              ///< of the mass, what the start leaves open
  Vec3   wind{5.0, 5.0, 1.0};                    ///< m/s
  double wind_time{5.0};                        ///< s
  double push{0.5}, push_time{0.3};              ///< N, s: what else acts on the load
  double cell{0.3}, cell_time{5.0};             ///< N, s: the slow error of a cell that is honest
  double uav_push{2.0}, uav_push_time{0.3};      ///< N, s: what the model of an aircraft leaves open, slowly,
  double uav_force{1.0};                         ///< N, and anew in each sample
  double load_force{1.0};                        ///< N, the same of the load
  double cable_noise{0.0015};                     ///< m, of a taut cable's length
  double spin_up{30.0};                           ///< rad/s^2, that the torques leave open at each sample: nobody knows to a centimetre where the hooks are
  double blame{40.0}, blame_time{0.1};           ///< the evidence that it takes, and over how long it is gathered; 1e9: nobody is ever blamed
  double tails{2.5};                             ///< deviations, from which on a cell's error or a push may grow fast; 0: never
  bool   turns{true};                            ///< two aircraft are asked for their forces in each step, not four
  bool   loudness{true};                         ///< learn how loud the IMUs are while all stands still
  bool   damping{true};                          ///< the cable's damping counts in its length
};

class JointFilter
{
public:
  static constexpr int kErrors = 132, kMoving = 48;
  using Error = Eigen::Matrix<double, kErrors, 1>;
  using Covariance = Eigen::MatrixXd;  ///< too large for Eigen's fixed sizes; made once

  /// Where each error is. Those that move by themselves come first.
  struct Is
  {
    static constexpr int uav(int i) { return 9 * i; }  ///< position, velocity, turn (world)
    static constexpr int load = 36, load_velocity = 39, load_turn = 42, load_rate = 45;
    static constexpr int uav_gyro(int i) { return 48 + 6 * i; }
    static constexpr int uav_accelerometer(int i) { return 51 + 6 * i; }
    static constexpr int load_gyro = 72, load_accelerometer = 75;
    static constexpr int wander(int i) { return 78 + 3 * i; }
    static constexpr int thrust = 90, wind = 94, push = 97, mass = 100, give = 101, inflow = 102, rotor_drag = 103;
    static constexpr int length = 104, range = 108, cell = 112, tension = 116;
    static constexpr int uav_push(int i) { return 120 + 3 * i; }  ///< body
  };

  struct Body
  {
    Vec3               position{Vec3::Zero()}, velocity{Vec3::Zero()};
    Eigen::Quaterniond attitude{Eigen::Quaterniond::Identity()};
    Vec3               rate{Vec3::Zero()};  ///< body
    Vec3               gyro_bias{Vec3::Zero()}, accelerometer_bias{Vec3::Zero()};
  };
  struct Estimate
  {
    std::array<Body, 4>   uav;
    Body                  load;
    std::array<Vec3, 4>   wander{Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};
    std::array<double, 4> thrust{1, 1, 1, 1}, length{}, range{}, cell{}, tension{};
    std::array<Vec3, 4>   uav_push{Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};  ///< N, body
    Vec3                  wind{Vec3::Zero()}, push{Vec3::Zero()};  ///< push: on the load, N, world
    double                mass{0}, give{0}, inflow{0}, rotor_drag{0};
  };

  explicit JointFilter(const Vehicle& vehicle, const JointTuning& tuning = {}) : vehicle_(vehicle), tuning_(tuning) {}

  void step(const Tick& tick)
  {
    if (!std::isfinite(tick.time) || (time_ && tick.time <= *time_ && tick.time > *time_ - 1.0)) {
      return;
    }
    if (time_ && std::abs(tick.time - *time_) > kGapMost) {
      started_ = false;
    }
    const double dt = time_ ? tick.time - *time_ : 0.0;
    time_ = tick.time;
    this->hear(tick, dt);
    if (!started_) {
      started_ = this->start(tick);
      return;
    }
    {
      JOINT_STAGE("filter: a step on");
      this->predict(dt);
    }
    {
      JOINT_STAGE("filter: forces");
      this->forces(dt);
    }
    {
      JOINT_STAGE("filter: a fix");
      this->fixes(tick);
    }
    {
      JOINT_STAGE("filter: lengths, ranges");
      this->cables(tick);
    }
    if (steps_ % 10 == 5) {
      this->even();
    }
    if (!p_.diagonal().allFinite() || !x_.load.position.allFinite() || this->deviation() > kLost) {
      started_ = false;
    }
  }

  double time() const { return time_.value_or(0.0); }
  /// Of the load's place, RMS of the three axes together, m.
  double deviation() const { return std::sqrt(p_.block<3, 3>(Is::load, Is::load).trace()); }
  Outside outside() const { return {x_.mass, x_.wind}; }
  const Estimate&   estimate() const { return x_; }
  const Covariance& covariance() const { return p_; }
  /// How little it expected of what it has heard so far. It counts the fixes, the ranges
  /// and the lengths. Of two filters on the same samples the one with less was the better model.
  double surprise() const { return surprise_; }
  /// Goes on from where another one is, and as uncertain, but for the errors that this one takes not to exist.
  void follow(const JointFilter& other)
  {
    const JointTuning own = tuning_;
    const double      surprise = surprise_;
    *this = other;
    tuning_ = own, surprise_ = surprise;
    const auto none = [&](int at, int n) {
      p_.middleCols(at, n).setZero(), p_.middleRows(at, n).setZero();
    };
    if (own.wander == 0) {
      none(Is::wander(0), 12), x_.wander.fill(Vec3::Zero());
    }
    if (own.range_off == 0) {
      none(Is::range, 4), x_.range.fill(0.0);
    }
    if (own.inflow == 0) {
      none(Is::inflow, 1), x_.inflow = 0;
    }
    if (own.rotor_drag == 0) {
      none(Is::rotor_drag, 1), x_.rotor_drag = 0;
    }
  }
  /// How often each was found wrong: four cells, the load, four aircraft.
  const std::array<int, 9>& blamed() const { return blamed_; }

  Learnt learnt() const
  {
    Learnt l;
    for (int i = 0; i < 4; ++i) {
      const Body& u = x_.uav[i];
      const Vec3  against = x_.wind - u.velocity;
      const Eigen::Matrix3d turn = u.attitude.toRotationMatrix();
      const Vec3  along(x_.rotor_drag, x_.rotor_drag, x_.inflow * heard_[i].spin);
      l.uavs[i] = {u.position, u.velocity, u.attitude, u.rate};
      l.uav_push[i] = turn * (x_.uav_push[i] + along.cwiseProduct(turn.transpose() * against));
    }
    l.tension = x_.tension, l.length = x_.length, l.strength = x_.thrust, l.give = x_.give, l.push = x_.push, l.deviation = this->deviation();
    return l;
  }

  std::optional<State> formation() const
  {
    if (!started_) {
      return std::nullopt;
    }
    State result = State::Zero();
    result.segment<3>(at::position) = x_.load.position;
    result.segment<4>(at::attitude) << x_.load.attitude.w(), x_.load.attitude.vec();
    result.segment<3>(at::velocity) = x_.load.velocity;
    result.segment<3>(at::body_rate) = x_.load.rate;
    for (int i = 0; i < 4; ++i) {
      const Line l = this->line(i);
      result.segment<3>(at::cable(i)) = -l.along;
      result.segment<3>(at::cable_rate(i)) = l.along.cross(l.speed) / l.length;
      // x_ has it a millisecond ago; in a snap that is long
      const Heard& h = heard_[i];
      const bool   snaps = h.cell && h.tension_jump > 5 * vehicle_.noise.tension;
      result[at::tension(i)] = std::max(0.0, x_.tension[i] + (snaps ? h.last_tension - h.tension : 0.0));
    }
    return result;
  }

private:
  static constexpr double kGapMost = 0.3;         // s, between two ticks
  static constexpr double kLost = 3.0;            // m
  static constexpr double kStill = 0.5, kStillForce = 1.0;  // m/s, m/s^2 from gravity: what counts as hanging still
  static constexpr double kLevelNose = 0.3;       // the horizontal part of the nose, below which a heading says nothing
  static constexpr double kGyroWalk = 1e-4, kAccelerometerWalk = 1e-3;  // of the biases, per root second
  static constexpr double kSlowWalk = 1e-3;       // of strength, mass, inflow and drag, per root second
  static constexpr double kAnyTension = 20.0;     // N: what a tension may be, before anybody says something
  static constexpr double kTaut = 1.0;            // N
  static constexpr double kAnyForce = 10.0, kAnyRate = 2.0;  // m/s^2, rad/s: of an aircraft that says nothing
  static constexpr double kModelForce = 1.0, kModelSpinUp = 4.0;  // m/s^2, rad/s^2: how well the load's accelerations are known without its IMU

  struct Line
  {
    Vec3   along;  ///< from the load's hook to the aircraft's
    double length;
    Vec3   speed;  ///< of the aircraft's end against the load's
    Vec3   load_lever, uav_lever;  ///< world
  };
  Line line(int i) const
  {
    const Body &u = x_.uav[i], &l = x_.load;
    Line        a;
    a.load_lever = l.attitude * vehicle_.load_hooks[i], a.uav_lever = u.attitude * vehicle_.uav_hook;
    const Vec3 off = u.position + a.uav_lever - l.position - a.load_lever;
    a.length = std::max(off.norm(), 0.1), a.along = off / a.length;
    a.speed = u.velocity + (u.attitude * u.rate).cross(a.uav_lever) - l.velocity - (l.attitude * l.rate).cross(a.load_lever);
    return a;
  }

  /// The slope of one number: where it is not zero.
  struct Row
  {
    int                    n{0};
    std::array<int, 64>    at;
    std::array<double, 64> by;
    void add(int where, double slope) { at[n] = where, by[n++] = slope; }
    template<class V>
    void add3(int where, const V& slope)
    {
      for (int k = 0; k < 3; ++k) {
        this->add(where + k, slope[k]);
      }
    }
  };
  static Eigen::Matrix3d cross(const Vec3& v)
  {
    Eigen::Matrix3d m;
    m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
    return m;
  }

  // ---- what is heard
  struct Heard
  {
    bool   imu{false}, rotors{false}, cell{false};
    Imu    sample{};
    double jump{0}, tension_jump{0};  ///< m/s^2, N: from the sample before to this one, of which nobody knows when between them it was
    double thrust{0}, spin{0}, tension{0};  ///< N as the file has it; sum of the speeds over that of hover; N
    double last_tension{0};
  };

  void hear(const Tick& tick, double dt)
  {
    const double hover = vehicle_.speedOf(vehicle_.uav_mass * vehicle_.gravity / 4);
    for (int i = 0; i < 4; ++i) {
      const auto& from = tick.aircraft[i];
      Heard&      h = heard_[i];
      h.imu = from.imu && sound(*from.imu);
      if (h.imu) {
        this->loud(i, h.sample, *from.imu, dt);
        h.jump = (from.imu->accelerometer - h.sample.accelerometer).norm();
        h.sample = *from.imu;
      }
      const bool had_cell = h.cell;
      h.rotors = from.rotor_speeds.has_value();
      if (h.rotors) {
        double thrust = 0, spin = 0;
        for (double speed : *from.rotor_speeds) {
          thrust += vehicle_.thrustOf(speed), spin += speed / hover;
        }
        h.rotors = std::isfinite(thrust);
        h.thrust = thrust, h.spin = spin;
      }
      h.cell = from.cell && std::abs(*from.cell) < 2 * 4 * vehicle_.rotor_max;
      if (h.cell) {  // the accelerometers are of the millisecond before; so is the mean of two samples
        h.tension = had_cell ? (*from.cell + h.last_tension) / 2 : *from.cell;
        h.tension_jump = had_cell ? std::abs(*from.cell - h.last_tension) : 0.0;
        h.last_tension = *from.cell;
      }
    }
    load_heard_ = tick.load && sound(*tick.load);
    if (load_heard_) {
      load_jump_ = (tick.load->accelerometer - load_sample_.accelerometer).norm();
      load_sample_ = *tick.load;
    }
  }

  /// The part of a jump from one sample to the next that is more than noise of @p loud makes, and by which it may be wrong.
  static double unsure(double jump, double loud)
  {
    return 0.5 * std::max(0.0, jump - 5.0 * loud);
  }

  /// While all stands still, one sample differs from the next by noise only.
  void loud(int i, const Imu& before, const Imu& now, double dt)
  {
    if (!tuning_.loudness || dt <= 0 || dt > 0.01) {
      return;
    }
    const double a = (now.accelerometer - before.accelerometer).squaredNorm() / 6, g = (now.gyro - before.gyro).squaredNorm() / 6;
    if (std::abs(now.accelerometer.norm() - vehicle_.gravity) > 3.0 || now.gyro.norm() > 0.5 || quiet_[i] >= 1000) {
      return;
    }
    const double part = 1.0 / ++quiet_[i];
    loud_a_[i] += part * (a - loud_a_[i]), loud_g_[i] += part * (g - loud_g_[i]);
  }
  double accelerometerNoise(int i) const
  {
    const double file = vehicle_.noise.accelerometer;
    return quiet_[i] < 100 ? file : std::clamp(std::sqrt(loud_a_[i]), 0.5 * file, 10 * file);
  }
  double gyroNoise(int i) const
  {
    const double file = vehicle_.noise.gyro;
    return quiet_[i] < 100 ? file : std::clamp(std::sqrt(loud_g_[i]), 0.5 * file, 10 * file);
  }

  // ---- the start
  bool start(const Tick& tick)
  {
    if (!load_heard_ || std::abs(load_sample_.accelerometer.norm() - vehicle_.gravity) > kStillForce) {
      return false;
    }
    for (int i = 0; i < 4; ++i) {
      const auto& fix = tick.aircraft[i].fix;
      if (!heard_[i].imu || !heard_[i].cell || !fix || !fix->position.allFinite() || !fix->velocity.allFinite() || !std::isfinite(fix->heading) ||
          fix->velocity.norm() > kStill) {
        return false;
      }
    }
    x_ = Estimate{};
    Error                    d = Error::Zero();
    const SensorNoise&       noise = vehicle_.noise;
    std::array<Vec3, 4>      hooks;
    Vec3                     middle = Vec3::Zero();
    for (int i = 0; i < 4; ++i) {
      const Fix&               fix = *tick.aircraft[i].fix;
      const Eigen::Quaterniond level = Eigen::Quaterniond::FromTwoVectors(heard_[i].sample.accelerometer, Vec3::UnitZ());
      const Vec3               nose = level * Vec3::UnitX();
      Body&                    u = x_.uav[i];
      u.position = fix.position, u.velocity.setZero(), u.rate.setZero();
      u.attitude = turnBy(Vec3(0, 0, fix.heading - std::atan2(nose.y(), nose.x()))) * level;
      d.segment<9>(Is::uav(i)) << Vec3::Constant(noise.position + tuning_.wander), Vec3::Constant(noise.velocity), Vec3::Constant(0.05);
      d.segment<3>(Is::uav_gyro(i)).setConstant(noise.gyro_bias);
      d.segment<3>(Is::uav_accelerometer(i)).setConstant(noise.accelerometer_bias);
      d.segment<3>(Is::wander(i)).setConstant(tuning_.wander), d.segment<3>(Is::uav_push(i)).setConstant(tuning_.uav_push);
      d[Is::thrust + i] = tuning_.thrust, d[Is::length + i] = tuning_.length, d[Is::range + i] = tuning_.range_off;
      d[Is::cell + i] = tuning_.cell, d[Is::tension + i] = kAnyTension;
      x_.length[i] = vehicle_.cable_length, x_.tension[i] = std::max(0.0, heard_[i].tension);
      hooks[i] = u.position + u.attitude * vehicle_.uav_hook;
      middle += hooks[i] / 4;
    }
    // turned so that its hooks point at the aircraft, and as far below them as the cables reach
    double sine = 0, cosine = 0, below = 0;
    for (int i = 0; i < 4; ++i) {
      const Vec3   out = hooks[i] - middle, hook = vehicle_.load_hooks[i];
      const double off = std::atan2(out.y(), out.x()) - std::atan2(hook.y(), hook.x());
      sine += std::sin(off), cosine += std::cos(off);
      const double sideways = out.head<2>().norm() - hook.head<2>().norm();
      below += std::sqrt(std::max(0.0, vehicle_.cable_length * vehicle_.cable_length - sideways * sideways)) / 4 + hook.z() / 4;
    }
    Body& l = x_.load;
    l.position = middle - Vec3(0, 0, below);
    l.attitude = turnBy(Vec3(0, 0, std::atan2(sine, cosine))) * Eigen::Quaterniond::FromTwoVectors(load_sample_.accelerometer, Vec3::UnitZ());
    this->hang();
    Vec3 held = Vec3::Zero();
    for (int i = 0; i < 4; ++i) {
      held += x_.tension[i] * this->line(i).along;
    }
    x_.mass = std::max(0.1, held.norm() / load_sample_.accelerometer.norm());
    x_.give = tuning_.give_mean;
    d.segment<12>(Is::load) << Vec3::Constant(0.1), Vec3::Constant(0.1), Vec3::Constant(0.1), Vec3::Constant(0.1);
    d.segment<3>(Is::load_gyro).setConstant(noise.gyro_bias), d.segment<3>(Is::load_accelerometer).setConstant(noise.accelerometer_bias);
    d.segment<3>(Is::wind) = tuning_.wind, d.segment<3>(Is::push).setConstant(tuning_.push);
    d[Is::mass] = tuning_.mass * vehicle_.load_mass, d[Is::give] = tuning_.give, d[Is::inflow] = tuning_.inflow, d[Is::rotor_drag] = tuning_.rotor_drag;
    p_.setZero(), p_.diagonal() = d.cwiseAbs2();
    sum_.setZero(), weight_.setZero(), level_.fill(0.0), refused_.fill(0), cables_ = -1e9;
    waiting_ = {};
    acceleration_.fill(Vec3::Zero());
    return true;
  }

  /// That guess is right for a formation that is alike on all sides. For any other: where cables of these lengths, with the pulls that the cells say, hold a load at rest.
  void hang()
  {
    using Misses = Eigen::Matrix<double, 11, 1>;
    using Pose = Eigen::Matrix<double, 6, 1>;
    Body&                    l = x_.load;
    const Eigen::Quaterniond level = l.attitude;
    const auto               miss = [&] {
      Misses m;
      Vec3   force = Vec3::Zero(), torque = Vec3::Zero();
      for (int i = 0; i < 4; ++i) {
        const Line a = this->line(i);
        m[i] = (a.length - x_.length[i] - tuning_.give_mean * x_.tension[i]) / 0.01;
        force += x_.tension[i] * a.along, torque += a.load_lever.cross(x_.tension[i] * a.along);
      }
      const Vec3 off = l.attitude * Vec3::UnitZ() - level * Vec3::UnitZ();
      m.segment<2>(4) = force.head<2>() / 0.5, m.segment<3>(6) = torque / 0.1, m.tail<2>() = off.head<2>() / 0.02;
      return m;
    };
    const auto go = [&](const Pose& by) { l.position += by.head<3>(), l.attitude = (turnBy(by.tail<3>()) * l.attitude).normalized(); };
    for (int pass = 0; pass < 10; ++pass) {
      const Body                   here = l;
      const Misses                 m = miss();
      Eigen::Matrix<double, 11, 6> slope;
      for (int j = 0; j < 6; ++j) {
        go(1e-5 * Pose::Unit(j));
        slope.col(j) = (miss() - m) / 1e-5;
        l = here;
      }
      const Pose by = -(slope.transpose() * slope + 1e-6 * Eigen::Matrix<double, 6, 6>::Identity()).ldlt().solve(slope.transpose() * m);
      go(by * std::min(1.0, 0.2 / std::max(by.norm(), 1e-9)));
    }
  }

  // ---- one step on
  struct Slopes  ///< of the step, but for the ones on the diagonal
  {
    struct Free
    {
      Eigen::Matrix3d velocity_turn, velocity_bias, turn_bias;  ///< for the load, turn_bias is of its rate
    };
    std::array<Free, 5>            free;
    Eigen::Matrix<double, 3, 3>    rate_rate, rate_turn, rate_place;
    std::array<Eigen::Matrix3d, 4> rate_uav, rate_uav_turn;
    Eigen::Matrix<double, 3, 4>    rate_tension;
    double                         dt;
  };

  /// Adds to three columns of @p Rows what three others are times the transpose of @p by.
  template<int Rows>
  static void add(double* __restrict to, const double* __restrict from, const Eigen::Matrix3d& by)
  {
    const double *a = from, *b = from + Rows, *c = from + 2 * Rows;
    for (int k = 0; k < 3; ++k, to += Rows) {
      const double x = by(k, 0), y = by(k, 1), z = by(k, 2);
      for (int i = 0; i < Rows; ++i) {
        to[i] += x * a[i] + y * b[i] + z * c[i];
      }
    }
  }

  /// @p m, of kErrors columns, by the slopes: m F^T.
  template<int Rows>
  static void turnColumns(double* m, const Slopes& f)
  {
    const auto                     at3 = [&](int c) { return m + c * Rows; };
    Eigen::Matrix<double, Rows, 3> rate = Eigen::Map<Eigen::Matrix<double, Rows, 3>>(at3(Is::load_rate));
    add<Rows>(rate.data(), at3(Is::load_rate), f.rate_rate);
    add<Rows>(rate.data(), at3(Is::load_turn), f.rate_turn);
    add<Rows>(rate.data(), at3(Is::load), f.rate_place);
    for (int i = 0; i < 4; ++i) {
      add<Rows>(rate.data(), at3(Is::uav(i)), f.rate_uav[i]);
      add<Rows>(rate.data(), at3(Is::uav(i) + 6), f.rate_uav_turn[i]);
      const double* __restrict tension = at3(Is::tension + i);
      for (int k = 0; k < 3; ++k) {
        double* __restrict to = rate.data() + k * Rows;
        for (int r = 0; r < Rows; ++r) {
          to[r] += f.rate_tension(k, i) * tension[r];
        }
      }
    }
    for (int b = 0; b < 5; ++b) {
      const int at = b < 4 ? Is::uav(b) : Is::load;
      double* __restrict       place = at3(at);
      const double* __restrict velocity = at3(at + 3);
      for (int r = 0; r < 3 * Rows; ++r) {
        place[r] += f.dt * velocity[r];
      }
      add<Rows>(at3(at + 3), at3(at + 6), f.free[b].velocity_turn);
      add<Rows>(at3(at + 3), at3(b < 4 ? Is::uav_accelerometer(b) : Is::load_accelerometer), f.free[b].velocity_bias);
      add<Rows>(at3(at + 6), at3(b < 4 ? Is::uav_gyro(b) : Is::load_rate), f.free[b].turn_bias);
    }
    Eigen::Map<Eigen::Matrix<double, Rows, 3>>(at3(Is::load_rate)) = rate;
  }

  /// Rounding makes the two halves of the covariance drift apart, and what they differ by grows until a variance is negative. Now and then they are made one again.
  void even()
  {
    constexpr int kBlock = 12;
    double*       p = p_.data();
    for (int a = 0; a < kErrors; a += kBlock) {
      for (int b = a; b < kErrors; b += kBlock) {
        for (int c = a; c < a + kBlock; ++c) {
          for (int r = std::max(b, c + 1); r < b + kBlock; ++r) {
            double &one = p[r + c * kErrors], &other = p[c + r * kErrors];
            one = other = 0.5 * (one + other);
          }
        }
      }
    }
  }

  /// @p n errors from @p first on forget what they were by @p keep, and are @p most in the long run.
  void fade(int first, int n, double keep, double most)
  {
    for (int c = 0; c < kErrors; ++c) {
      double* column = p_.data() + c * kErrors + first;
      for (int r = 0; r < n; ++r) {
        column[r] *= keep;
      }
    }
    p_.middleCols(first, n) *= keep;
    p_.diagonal().segment(first, n).array() += (1 - keep * keep) * most * most;
  }

  void predict(double dt)
  {
    const Vec3         up(0, 0, vehicle_.gravity);
    const SensorNoise& noise = vehicle_.noise;
    Slopes&            f = slopes_;
    f.dt = dt;
    Eigen::Matrix<double, kMoving, 1> more;
    // the torques of the cables first: they are of the state before
    {
      Body&                 l = x_.load;
      const Eigen::Matrix3d back = l.attitude.conjugate().toRotationMatrix();
      const Vec3            momentum = vehicle_.load_inertia.cwiseProduct(l.rate);
      Vec3                  torque = -l.rate.cross(momentum);
      const Eigen::Matrix3d per = Eigen::Matrix3d((dt * vehicle_.load_inertia.cwiseInverse()).asDiagonal());
      f.rate_rate = per * (cross(momentum) - cross(l.rate) * vehicle_.load_inertia.asDiagonal());
      f.rate_turn.setZero(), f.rate_place.setZero();
      for (int i = 0; i < 4; ++i) {
        const Line            a = this->line(i);
        const double          t = x_.tension[i];
        const Eigen::Matrix3d arm = per * cross(vehicle_.load_hooks[i]) * back;
        const Eigen::Matrix3d across = t / a.length * (Eigen::Matrix3d::Identity() - a.along * a.along.transpose());
        const Eigen::Matrix3d by = arm * across;
        torque += vehicle_.load_hooks[i].cross(back * (t * a.along));
        f.rate_tension.col(i) = arm * a.along;
        f.rate_uav[i] = by, f.rate_uav_turn[i] = -by * cross(a.uav_lever);
        f.rate_place -= by;
        f.rate_turn += by * cross(a.load_lever) + arm * cross(t * a.along);
      }
      const Vec3 rate = l.rate + dt * torque.cwiseQuotient(vehicle_.load_inertia);
      // its place: by its IMU, or, without one, by the forces
      Vec3   force = vehicle_.drag(vehicle_.load_area, l.velocity, x_.wind) + x_.push;
      double open = std::hypot(noise.accelerometer, unsure(load_jump_, noise.accelerometer));
      Vec3   felt;
      if (load_heard_) {
        felt = l.attitude * turnBy(0.5 * dt * l.rate) * (load_sample_.accelerometer - l.accelerometer_bias);
        f.free[4].velocity_bias = -dt * l.attitude.toRotationMatrix();
      } else {
        for (int i = 0; i < 4; ++i) {
          force += x_.tension[i] * this->line(i).along;
        }
        felt = force / x_.mass, open = kModelForce * std::sqrt(0.1 / dt);  // it is wrong by the same for a tenth of a second
        f.free[4].velocity_bias.setZero();
      }
      f.free[4].velocity_turn = load_heard_ ? Eigen::Matrix3d(-dt * cross(felt)) : Eigen::Matrix3d(Eigen::Matrix3d::Zero());
      f.free[4].turn_bias = dt * l.attitude.toRotationMatrix();
      l.position += dt * l.velocity + 0.5 * dt * dt * (felt - up);
      l.velocity += dt * (felt - up);
      l.attitude = (l.attitude * turnBy(0.5 * dt * (l.rate + rate))).normalized();
      l.rate = rate;
      more.segment<12>(Is::load) << Vec3::Constant(1e-10), Vec3::Constant(std::pow(open * dt, 2)), Vec3::Constant(1e-12),
        Vec3::Constant(load_heard_ ? std::pow(tuning_.spin_up * dt, 2) : kModelSpinUp * kModelSpinUp * 0.1 * dt);
    }
    for (int i = 0; i < 4; ++i) {
      Body& u = x_.uav[i];
      if (heard_[i].imu) {
        const Imu& s = heard_[i].sample;
        u.rate = s.gyro - u.gyro_bias;
        const Vec3 felt = u.attitude * turnBy(0.5 * dt * u.rate) * (s.accelerometer - u.accelerometer_bias);
        f.free[i].velocity_turn = -dt * cross(felt);
        f.free[i].velocity_bias = -dt * u.attitude.toRotationMatrix();
        f.free[i].turn_bias = -dt * u.attitude.toRotationMatrix();
        acceleration_[i] = felt - up;
        more.segment<9>(Is::uav(i)) << Vec3::Constant(1e-10), Vec3::Constant(std::pow(std::hypot(accelerometerNoise(i), unsure(heard_[i].jump, accelerometerNoise(i))) * dt, 2)),
          Vec3::Constant(std::pow(gyroNoise(i) * dt, 2));
      } else {  // it goes on as it did, more or less
        acceleration_[i] *= std::exp(-dt / 0.2), u.rate *= std::exp(-dt / 0.1);
        f.free[i].velocity_turn.setZero(), f.free[i].velocity_bias.setZero(), f.free[i].turn_bias.setZero();
        // what is not known lasts some tenths of a second, so it counts for more than one step
        more.segment<9>(Is::uav(i)) << Vec3::Constant(1e-10), Vec3::Constant(kAnyForce * kAnyForce * 0.1 * dt), Vec3::Constant(kAnyRate * kAnyRate * 0.1 * dt);
      }
      u.position += dt * u.velocity + 0.5 * dt * dt * acceleration_[i];
      u.velocity += dt * acceleration_[i];
      u.attitude = (u.attitude * turnBy(dt * u.rate)).normalized();
    }

    // F P F^T: the rows that F leaves alone are those of P F^T, and what F does to the others it does to the columns of their transpose
    turnColumns<kErrors>(p_.data(), f);
    double *       p = p_.data(), *t = turned_.data();
    constexpr int  kBlock = 12;
    const auto     swap = [&](auto each) {
      for (int from = 0; from < kErrors; from += kBlock) {
        for (int m = 0; m < kMoving; ++m) {
          for (int r = from; r < from + kBlock; ++r) {
            each(p[r + m * kErrors], t[m + r * kMoving]);
          }
        }
      }
    };
    swap([](double& in, double& out) { out = in; });
    turnColumns<kMoving>(t, f);
    for (int c = 0; c < kErrors; ++c) {
      std::copy_n(t + c * kMoving, kMoving, p + c * kErrors);
    }
    swap([](double& out, double& in) { out = in; });
    p_.diagonal().head<kMoving>() += more;

    auto d = p_.diagonal();
    d.segment<30>(Is::uav_gyro(0)).array() += kAccelerometerWalk * kAccelerometerWalk * dt;
    for (int i = 0; i < 5; ++i) {
      d.segment<3>(48 + 6 * i).array() += (kGyroWalk * kGyroWalk - kAccelerometerWalk * kAccelerometerWalk) * dt;
    }
    d[Is::mass] += kSlowWalk * kSlowWalk * dt;
    for (int k : {0, 1, 2, 3}) {
      d[Is::thrust + k] += tuning_.thrust > 0 ? kSlowWalk * kSlowWalk * dt : 0;
    }
    if (tuning_.wander > 0) {
      const double keep = std::exp(-dt / tuning_.wander_time);
      this->fade(Is::wander(0), 12, keep, tuning_.wander);
      for (Vec3& w : x_.wander) {
        w *= keep;
      }
    }
    const double wind = std::exp(-dt / tuning_.wind_time), push = std::exp(-dt / tuning_.push_time), cell = std::exp(-dt / tuning_.cell_time);
    this->fade(Is::wind, 2, wind, tuning_.wind.x()), this->fade(Is::wind + 2, 1, wind, tuning_.wind.z());
    x_.wind *= wind;
    this->fade(Is::push, 3, push, tuning_.push), x_.push *= push;
    d.segment<3>(Is::push).array() += level_[4] * 100.0 * dt / 0.1;
    const double uav_push = std::exp(-dt / tuning_.uav_push_time);
    this->fade(Is::uav_push(0), 12, uav_push, tuning_.uav_push);
    for (int i = 0; i < 4; ++i) {
      x_.uav_push[i] *= uav_push;
      d.segment<3>(Is::uav_push(i)).array() += level_[5 + i] * 100.0 * dt / 0.1;
    }
    this->fade(Is::cell, 4, cell, tuning_.cell);
    for (int i = 0; i < 4; ++i) {
      x_.cell[i] *= cell;
      d[Is::cell + i] += level_[i] * 4.0 * dt / 0.1;
    }
    // what is found to be larger than it should be may well be larger still: the tails are heavy
    if (tuning_.tails > 0) {
      const auto grow = [&](int at, int n, double found, double most) {
        const double times = found / (most * tuning_.tails);
        if (most > 0 && times > 1) {
          d.segment(at, n).array() += std::min(times * times, 100.0) * most * most * dt / 0.1;
        }
      };
      for (int i = 0; i < 4; ++i) {
        grow(Is::cell + i, 1, std::abs(x_.cell[i]), tuning_.cell);
        grow(Is::uav_push(i), 3, x_.uav_push[i].norm(), tuning_.uav_push);
      }
      grow(Is::push, 3, x_.push.norm(), tuning_.push);
    }
    for (double& level : level_) {
      level *= std::exp(-dt / 0.5);
    }
  }

  // ---- what is measured
  /// Some numbers that were measured together: @p off is by how much more than was expected.
  template<int M>
  struct Said
  {
    std::array<Row, M>          rows;
    Eigen::Matrix<double, M, 1> off{Eigen::Matrix<double, M, 1>::Zero()}, variance{Eigen::Matrix<double, M, 1>::Constant(kNothing)};
    Eigen::Matrix<double, kErrors, M> ph;  ///< the covariance by the slopes,
    Eigen::Matrix<double, M, M>       spread;  ///< and the slopes by that: of what was expected
  };
  static constexpr double kNothing = 1e8;  ///< the variance of what was not measured

  template<int M>
  void expect(Said<M>& s) const
  {
#ifdef JOINT_RECORD
    for (int m = 0; m < M; ++m) {
      JOINT_RECORD(s.rows[m], s.off[m]);
    }
#endif
    for (int m = 0; m < M; ++m) {
      const Row& r = s.rows[m];
      double* __restrict to = s.ph.data() + m * kErrors;
      std::fill_n(to, kErrors, 0.0);
      int k = 0;
      for (; k + 4 <= r.n; k += 4) {
        const double *a = p_.data() + r.at[k] * kErrors, *b = p_.data() + r.at[k + 1] * kErrors, *c = p_.data() + r.at[k + 2] * kErrors,
                     *d = p_.data() + r.at[k + 3] * kErrors;
        const double x = r.by[k], y = r.by[k + 1], z = r.by[k + 2], w = r.by[k + 3];
        for (int i = 0; i < kErrors; ++i) {
          to[i] += x * a[i] + y * b[i] + z * c[i] + w * d[i];
        }
      }
      for (; k < r.n; ++k) {
        const double* a = p_.data() + r.at[k] * kErrors;
        for (int i = 0; i < kErrors; ++i) {
          to[i] += r.by[k] * a[i];
        }
      }
      for (k = 0; k < r.n; ++k) {
        s.off[m] -= r.by[k] * by_[r.at[k]];
      }
    }
    for (int m = 0; m < M; ++m) {
      for (int n = m; n < M; ++n) {
        double sum = 0;
        for (int k = 0; k < s.rows[m].n; ++k) {
          sum += s.rows[m].by[k] * s.ph(s.rows[m].at[k], n);
        }
        s.spread(m, n) = s.spread(n, m) = sum;
      }
    }
  }

  /// @p sure: the inverse of the whole spread.
  template<int M>
  void take(const Said<M>& s, const Eigen::Matrix<double, M, M>& sure)
  {
    by_.noalias() += s.ph * (sure * s.off);
    const Eigen::Matrix<double, kErrors, M> gain = s.ph * sure;
    for (int j = 0; j < kErrors; ++j) {
      double* __restrict to = p_.data() + j * kErrors;
      std::array<double, M> by;
      for (int m = 0; m < M; ++m) {
        by[m] = gain(j, m);
      }
      int m = 0;
      for (; m + 4 <= M; m += 4) {
        const double *a = s.ph.data() + m * kErrors, *b = a + kErrors, *c = b + kErrors, *d = c + kErrors;
        const double  x = by[m], y = by[m + 1], z = by[m + 2], w = by[m + 3];
        for (int i = 0; i < kErrors; ++i) {
          to[i] -= x * a[i] + y * b[i] + z * c[i] + w * d[i];
        }
      }
      if constexpr (M % 4 == 3) {
        const double *a = s.ph.data() + m * kErrors, *b = a + kErrors, *c = b + kErrors;
        const double  x = by[m], y = by[m + 1], z = by[m + 2];
        for (int i = 0; i < kErrors; ++i) {
          to[i] -= x * a[i] + y * b[i] + z * c[i];
        }
      } else {
        static_assert(M % 4 == 0);
      }
    }
  }

  /// How little it expected this, before anything is made uncertain: minus twice the logarithm of its likelihood.
  template<int M>
  void tally(const Said<M>& s)
  {
    Eigen::Matrix<double, M, M> whole = s.spread;
    whole.diagonal() += s.variance;
    const Eigen::LDLT<Eigen::Matrix<double, M, M>> parts(whole);
    surprise_ += s.off.dot(parts.solve(s.off)) + parts.vectorD().array().max(1e-300).log().sum();
  }

  /// Takes them in. What is more than @p most deviations off counts as if it were that far off: it still pulls, for the estimate may be what is wrong.
  template<int M>
  void correct(Said<M>& s, const std::array<double, M>& most, bool counts = false)
  {
    this->expect(s);
    if (counts) {
      this->tally(s);
    }
    Eigen::Matrix<double, M, M> spread = s.spread;
    for (int m = 0; m < M; ++m) {
      const double all = s.spread(m, m) + s.variance[m];
      spread(m, m) = all * std::max(1.0, std::abs(s.off[m]) / (std::sqrt(all) * most[m]));
    }
    this->take<M>(s, spread.ldlt().solve(Eigen::Matrix<double, M, M>::Identity()));
  }

  void move()
  {
    const auto turn = [](Body& b, const Vec3& by) { b.attitude = (turnBy(by) * b.attitude).normalized(); };
    for (int i = 0; i < 4; ++i) {
      Body& u = x_.uav[i];
      u.position += by_.segment<3>(Is::uav(i)), u.velocity += by_.segment<3>(Is::uav(i) + 3), turn(u, by_.segment<3>(Is::uav(i) + 6));
      u.gyro_bias += by_.segment<3>(Is::uav_gyro(i)), u.accelerometer_bias += by_.segment<3>(Is::uav_accelerometer(i));
      u.rate -= by_.segment<3>(Is::uav_gyro(i));
      x_.wander[i] += by_.segment<3>(Is::wander(i)), x_.uav_push[i] += by_.segment<3>(Is::uav_push(i));
      x_.thrust[i] += by_[Is::thrust + i], x_.length[i] += by_[Is::length + i], x_.range[i] += by_[Is::range + i], x_.cell[i] += by_[Is::cell + i];
      x_.tension[i] = std::max(0.0, x_.tension[i] + by_[Is::tension + i]);
    }
    Body& l = x_.load;
    l.position += by_.segment<3>(Is::load), l.velocity += by_.segment<3>(Is::load_velocity), turn(l, by_.segment<3>(Is::load_turn));
    l.rate += by_.segment<3>(Is::load_rate), l.gyro_bias += by_.segment<3>(Is::load_gyro), l.accelerometer_bias += by_.segment<3>(Is::load_accelerometer);
    x_.wind += by_.segment<3>(Is::wind), x_.push += by_.segment<3>(Is::push);
    x_.mass = std::max(0.1, x_.mass + by_[Is::mass]), x_.give = std::max(1e-5, x_.give + by_[Is::give]);
    x_.inflow += by_[Is::inflow], x_.rotor_drag += by_[Is::rotor_drag];
    moved_ += by_;
    by_.setZero();
  }

  static Eigen::Matrix3d dragSlope(double half, const Vec3& against)
  {
    const double speed = std::max(against.norm(), 1e-6);
    return half * (speed * Eigen::Matrix3d::Identity() + against * against.transpose() / speed);
  }

  void forces(double dt)
  {
    const SensorNoise& noise = vehicle_.noise;
    p_.middleCols<4>(Is::tension).setZero();
    p_.middleRows<4>(Is::tension).setZero();
    p_.diagonal().segment<4>(Is::tension).setConstant(kAnyTension * kAnyTension);
    ++steps_;
    std::array<Line, 4> lines;
    for (int i = 0; i < 4; ++i) {
      lines[i] = this->line(i);
    }
    constexpr double kBefore = 0.001;  // s: the accelerometers are of the step that ended now

    // 1. each aircraft: its mass times what it feels is what its rotors, the air and its cable do
    for (int i = 0; i < 4; ++i) {
      const Heard& h = heard_[i];
      // what the rotors do is known too badly to be asked for each time, unless there is no better witness, or something happens
      const bool rests = tuning_.turns && (steps_ + i) % 2 == 0 && h.cell && std::abs(x_.cell[i]) < 1.0 && h.tension_jump < 5 * noise.tension;
      if (!h.imu || !h.rotors || rests) {
        continue;
      }
      const Body&           u = x_.uav[i];
      const Eigen::Matrix3d back = (u.attitude * turnBy(-kBefore * u.rate)).conjugate().toRotationMatrix();
      const Line&           a = lines[i];
      const double          t = x_.tension[i], half = 0.5 * vehicle_.air_density * vehicle_.uav_area;
      const Vec3            against = x_.wind - u.velocity, against_body = back * against;
      const Vec3            drag = half * against.norm() * against, pull = t * a.along;
      const Vec3            along(x_.rotor_drag, x_.rotor_drag, x_.inflow * h.spin);
      const Eigen::Matrix3d across = t / a.length * (Eigen::Matrix3d::Identity() - a.along * a.along.transpose());
      const Vec3            expected = Vec3(0, 0, x_.thrust[i] * h.thrust) + along.cwiseProduct(against_body) + back * (drag - pull) + x_.uav_push[i];
      const Vec3            off = vehicle_.uav_mass * (h.sample.accelerometer - u.accelerometer_bias) - expected;
      const Eigen::Matrix3d by_air = along.asDiagonal() * back + back * dragSlope(half, against), by_place = -back * across;
      const Eigen::Matrix3d by_turn = along.asDiagonal() * back * cross(against) + back * cross(drag - pull) + back * across * cross(a.uav_lever);
      const Eigen::Matrix3d by_load_turn = -back * across * cross(a.load_lever);
      const Vec3            by_tension = -back * a.along;
      const double          sample = vehicle_.uav_mass * std::hypot(accelerometerNoise(i), unsure(h.jump, accelerometerNoise(i))), model = tuning_.uav_force;
      Said<3>               said;
      said.off = off, said.variance.setConstant(sample * sample + model * model);
      for (int k = 0; k < 3; ++k) {
        Row& r = said.rows[k];
        r.add(Is::tension + i, by_tension[k]);
        r.add3(Is::uav(i), by_place.row(k)), r.add3(Is::uav(i) + 3, -by_air.row(k)), r.add3(Is::uav(i) + 6, by_turn.row(k));
        r.add(Is::uav_accelerometer(i) + k, vehicle_.uav_mass), r.add(Is::uav_push(i) + k, 1);
        r.add3(Is::load, -by_place.row(k)), r.add3(Is::load_turn, by_load_turn.row(k));
        r.add3(Is::wind, by_air.row(k));
        if (k == 2) {
          r.add(Is::thrust + i, h.thrust), r.add(Is::inflow, h.spin * against_body.z());
        } else {
          r.add(Is::rotor_drag, against_body[k]);
        }
      }
      this->correct<3>(said, {4.0, 4.0, 4.0});
    }

    // 2. the cells, and the load: its mass times what it feels is what the cables, the air and something else do. Together, so that they can be weighed
    using Seven = Eigen::Matrix<double, 7, 1>;
    Said<7> all;
    auto&   rows = all.rows;
    Seven & off = all.off, &variance = all.variance;
    for (int i = 0; i < 4; ++i) {
      rows[i].add(Is::tension + i, 1), rows[i].add(Is::cell + i, 1);
      if (heard_[i].cell) {
        off[i] = heard_[i].tension - x_.tension[i] - x_.cell[i], variance[i] = std::pow(std::hypot(noise.tension, unsure(heard_[i].tension_jump, noise.tension)), 2);
      }
    }
    const Body& l = x_.load;
    {
      const Eigen::Matrix3d there = (l.attitude * turnBy(-kBefore * l.rate)).toRotationMatrix();
      const Vec3            felt = load_heard_ ? Vec3(there * (load_sample_.accelerometer - l.accelerometer_bias)) : Vec3(Vec3::Zero());
      const Vec3            against = x_.wind - l.velocity;
      const double          half = 0.5 * vehicle_.air_density * vehicle_.load_area;
      Vec3                  force = half * against.norm() * against + x_.push;
      const Eigen::Matrix3d by_air = dragSlope(half, against);
      Eigen::Matrix3d       by_place = Eigen::Matrix3d::Zero(), by_turn = x_.mass * cross(felt);
      std::array<Eigen::Matrix3d, 4> across;
      for (int i = 0; i < 4; ++i) {
        const Line& a = lines[i];
        across[i] = x_.tension[i] / a.length * (Eigen::Matrix3d::Identity() - a.along * a.along.transpose());
        force += x_.tension[i] * a.along;
        by_place -= across[i], by_turn += across[i] * cross(a.load_lever);
      }
      for (int k = 0; k < 3; ++k) {
        Row& r = rows[4 + k];
        for (int i = 0; i < 4; ++i) {
          r.add(Is::tension + i, lines[i].along[k]);
          r.add3(Is::uav(i), across[i].row(k)), r.add3(Is::uav(i) + 6, -across[i].row(k) * cross(lines[i].uav_lever));
        }
        r.add3(Is::load, by_place.row(k)), r.add3(Is::load_turn, by_turn.row(k)), r.add3(Is::load_velocity, -by_air.row(k)), r.add3(Is::wind, by_air.row(k));
        r.add3(Is::load_accelerometer, x_.mass * there.row(k)), r.add(Is::push + k, 1);
        // by what was felt a step ago: the noise of this one, and that of the tensions, is in `off` as well, and the two together would push the mass away
        r.add(Is::mass, -(load_heard_ ? felt_before_ : felt)[k]);
        if (load_heard_) {
          off[4 + k] = x_.mass * felt[k] - force[k];
          variance[4 + k] = std::pow(x_.mass * std::hypot(noise.accelerometer, unsure(load_jump_, noise.accelerometer)), 2) + tuning_.load_force * tuning_.load_force;
        }
      }
      felt_before_ = felt;
    }
    this->expect(all);
    const auto inverse = [&] {
      const Eigen::Matrix<double, 7, 7> whole = all.spread + Eigen::Matrix<double, 7, 7>(variance.asDiagonal());
      return Eigen::Matrix<double, 7, 7>(whole.ldlt().solve(Eigen::Matrix<double, 7, 7>::Identity()));
    };
    Eigen::Matrix<double, 7, 7> sure = inverse();
    if (this->weigh(sure * off, sure, lines, dt, all)) {
      sure = inverse();
    }
    this->take<7>(all, sure);

    // 3. how the load turns
    if (load_heard_) {
      Said<3> said;
      said.off = load_sample_.gyro - l.gyro_bias - l.rate, said.variance.setConstant(noise.gyro * noise.gyro);
      for (int k = 0; k < 3; ++k) {
        said.rows[k].add(Is::load_rate + k, 1), said.rows[k].add(Is::load_gyro + k, 1);
      }
      this->correct<3>(said, {5.0, 5.0, 5.0});
    }
    this->move();
  }

  /// Which one error would explain what does not fit, over the last tenth of a second: a cell, a push on the load, or a push on an aircraft (which makes that
  /// aircraft's own idea of its tension wrong). The best of them is made uncertain, at once: a push that is
  /// taken in before it is known for one ends up in the load's mass. What it then turns out to be, the filter finds.
  bool weigh(const Eigen::Matrix<double, 7, 1>& said, const Eigen::Matrix<double, 7, 7>& sure, const std::array<Line, 4>& lines, double dt,
             Said<7>& all)
  {
    const double keep = std::exp(-dt / tuning_.blame_time);
    sum_ = keep * sum_ + said, weight_ = keep * weight_ + sure;
    std::array<double, 9> evidence{}, size{};
    Vec3                  push = Vec3::Zero();
    // in this one step, for what comes at once; else it would drown in all the steps in which nothing was wrong
    for (const auto& [sum, weight] : {std::pair(&said, &sure), std::pair(&std::as_const(sum_), &std::as_const(weight_))}) {
      const auto one = [&](int what, const Eigen::Matrix<double, 7, 1>& like) {
        const double by = like.dot(*weight * like), of = like.dot(*sum);
        if (by > 1e-9 && of * of / by > evidence[what]) {
          evidence[what] = of * of / by, size[what] = of / by;
        }
      };
      for (int i = 0; i < 4; ++i) {
        Eigen::Matrix<double, 7, 1> like = Eigen::Matrix<double, 7, 1>::Unit(i);
        if (heard_[i].cell) {
          one(i, like);
        }
        like.tail<3>() = lines[i].along;
        one(5 + i, like);
      }
      const Vec3   by = weight->bottomRightCorner<3, 3>().ldlt().solve(sum->tail<3>());
      const double all_three = load_heard_ ? by.dot(sum->tail<3>()) - 6 : 0;  // it has three numbers to fit with, the others one
      if (all_three > evidence[4]) {
        evidence[4] = all_three, push = by;
      }
    }
    const int worst = static_cast<int>(std::ranges::max_element(evidence) - evidence.begin());
    if (!(evidence[worst] > tuning_.blame)) {
      return false;
    }
    ++blamed_[worst];
    level_[worst] = 1.0;
    if (worst < 4) {
      const double more = size[worst] * size[worst];
      p_(Is::cell + worst, Is::cell + worst) += more, all.ph(Is::cell + worst, worst) += more, all.spread(worst, worst) += more;
    } else if (worst == 4) {
      const double more = push.squaredNorm();
      for (int k = 0; k < 3; ++k) {
        p_(Is::push + k, Is::push + k) += more, all.ph(Is::push + k, 4 + k) += more, all.spread(4 + k, 4 + k) += more;
      }
    } else {
      p_.diagonal().segment<3>(Is::uav_push(worst - 5)).array() += size[worst] * size[worst];
    }
    sum_.setZero(), weight_.setZero();
    return true;
  }

  void fixes(const Tick& tick)
  {
    const SensorNoise& noise = vehicle_.noise;
    for (int i = 0; i < 4; ++i) {
      const auto& fix = tick.aircraft[i].fix;
      if (!fix || !fix->position.allFinite() || !fix->velocity.allFinite() || !std::isfinite(fix->heading)) {
        continue;
      }
      const Body& u = x_.uav[i];
      const int   at = Is::uav(i);
      const Vec3  place = fix->position - u.position - x_.wander[i], speed = fix->velocity - u.velocity;
      const auto  far = [&](const Vec3& off, int where, double loud) {
        return (off.array().square() / (p_.diagonal().segment<3>(where).array() + loud * loud)).sum() > 75.0;
      };
      if (far(place, at, noise.position + tuning_.wander) || far(speed, at + 3, noise.velocity)) {
        if (++refused_[i] < 10) {
          continue;
        }
        // so many cannot be wrong, but its IMU can have been: it is put where they say, and nothing else is moved by that
        Body& there = x_.uav[i];
        there.position = fix->position - x_.wander[i], there.velocity = fix->velocity;
        p_.middleCols<6>(at).setZero(), p_.middleRows<6>(at).setZero();
        p_.diagonal().segment<3>(at).setConstant(noise.position * noise.position + tuning_.wander * tuning_.wander);
        p_.diagonal().segment<3>(at + 3).setConstant(4 * noise.velocity * noise.velocity);
        by_.segment<6>(at).setZero(), refused_[i] = 0;
        waiting_[i].reset();
        continue;
      }
      refused_[i] = 0;
      waiting_[i].emplace();
      Said<7>& said = waiting_[i]->said;
      waiting_[i]->moved = moved_;
      for (int k = 0; k < 3; ++k) {
        said.rows[k].add(at + k, 1), said.rows[k].add(Is::wander(i) + k, 1), said.rows[3 + k].add(at + 3 + k, 1);
      }
      said.off.head<3>() = place, said.off.segment<3>(3) = speed;
      said.variance.head<3>().setConstant(noise.position * noise.position), said.variance.segment<3>(3).setConstant(noise.velocity * noise.velocity);
      const Vec3   nose = u.attitude * Vec3::UnitX();
      const double level = nose.head<2>().squaredNorm();
      if (level > kLevelNose * kLevelNose) {
        said.rows[6].add3(at + 6, Vec3(nose.cross(Vec3(-nose.y() / level, nose.x() / level, 0))));  // of the turn x nose
        said.off[6] = std::remainder(fix->heading - std::atan2(nose.y(), nose.x()), 2 * std::numbers::pi), said.variance[6] = noise.heading * noise.heading;
      }
    }
    // One aircraft in each step: together they would make this step twice as long as the others. What was off has changed meanwhile by what others have corrected.
    for (int n = 0; n < 4; ++n) {
      const int i = next_ = (next_ + 1) % 4;
      if (waiting_[i]) {
        Said<7>& said = waiting_[i]->said;
        for (int m = 0; m < 7; ++m) {
          for (int k = 0; k < said.rows[m].n; ++k) {
            said.off[m] -= said.rows[m].by[k] * (moved_[said.rows[m].at[k]] - waiting_[i]->moved[said.rows[m].at[k]]);
          }
        }
        this->correct<7>(said, {1e3, 1e3, 1e3, 1e3, 1e3, 1e3, 5.0}, true);
        waiting_[i].reset();
        this->move();
        break;
      }
    }
  }

  void cables(const Tick& tick)
  {
    // not in the step of the fixes, which is the longest; but in time, if there is a fix in every step
    const bool fixed = std::ranges::any_of(tick.aircraft, [](const auto& a) { return a.fix.has_value(); });
    const bool due = std::abs(*time_ - cables_) > (fixed ? 0.04 : 0.02) - 1e-6;
    bool       any_range = false, any_length = false;
    Said<4>    ranges, lengths;
    for (int i = 0; i < 4; ++i) {
      const auto& range = tick.aircraft[i].range;
      const bool  taut = due && x_.tension[i] > kTaut, measured = range && std::isfinite(*range);
      if (!taut && !measured) {
        continue;
      }
      any_range |= measured, any_length |= taut;
      const Line a = this->line(i);
      Row&       r = lengths.rows[i];
      r.add3(Is::uav(i), a.along), r.add3(Is::uav(i) + 6, Vec3(a.uav_lever.cross(a.along)));
      r.add3(Is::load, Vec3(-a.along)), r.add3(Is::load_turn, Vec3(-a.load_lever.cross(a.along)));
      if (measured) {
        ranges.rows[i] = r;
        ranges.rows[i].add(Is::range + i, 1);
        ranges.off[i] = *range - a.length - x_.range[i], ranges.variance[i] = vehicle_.noise.range * vehicle_.noise.range;
      }
      if (taut) {  // it is as long as its tension says; what its damping holds stretches nothing
        const double held = tuning_.damping ? vehicle_.cable_damping * a.speed.dot(a.along) : 0.0, pull = x_.tension[i] - held;
        r.add(Is::length + i, -1), r.add(Is::give, -pull), r.add(Is::tension + i, -x_.give);
        if (tuning_.damping) {
          const double by = x_.give * vehicle_.cable_damping;
          r.add3(Is::uav(i) + 3, Vec3(by * a.along)), r.add3(Is::load_velocity, Vec3(-by * a.along));
        }
        lengths.off[i] = x_.length[i] + x_.give * pull - a.length, lengths.variance[i] = tuning_.cable_noise * tuning_.cable_noise;
      }
    }
    if (any_range) {
      this->correct<4>(ranges, {4, 4, 4, 4}, true);
    }
    if (any_length) {
      this->correct<4>(lengths, {4, 4, 4, 4}, true);
    }
    if (due) {
      cables_ = *time_;
    }
    if (any_range || any_length) {
      this->move();
    }
  }

  Vehicle                      vehicle_;
  JointTuning                  tuning_;
  Estimate                     x_{};
  Covariance                   p_{Covariance::Zero(kErrors, kErrors)};
  Error                        by_{Error::Zero()};  ///< corrections that are not in x_ yet
  Slopes                       slopes_{};
  Eigen::Matrix<double, kMoving, kErrors> turned_;
  std::optional<double>        time_;
  bool                         started_{false}, load_heard_{false};
  double                       load_jump_{0};  ///< m/s^2
  std::array<Heard, 4>         heard_{};
  Imu                          load_sample_{Vec3::Zero(), Vec3::Zero()};
  std::array<Vec3, 4>          acceleration_{Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};
  struct Waiting
  {
    Said<7> said;
    Error   moved;
  };
  std::array<std::optional<Waiting>, 4> waiting_;  ///< fixes that are not taken in yet
  Error                        moved_{Error::Zero()};  ///< all corrections so far
  int                          next_{0};
  std::array<int, 4>           quiet_{}, refused_{};
  std::array<double, 4>        loud_a_{}, loud_g_{};
  Vec3                         felt_before_{0, 0, 9.8};
  long                         steps_{0};
  double                       surprise_{0};
  double                       cables_{-1e9};
  // the weighing: cells 0 to 3, the load 4, aircraft 5 to 8
  Eigen::Matrix<double, 7, 1>  sum_{Eigen::Matrix<double, 7, 1>::Zero()};
  Eigen::Matrix<double, 7, 7>  weight_{Eigen::Matrix<double, 7, 7>::Zero()};
  std::array<double, 9>        level_{};
  std::array<int, 9>           blamed_{};
};

/// What a world looks like in which the file and the fixes can be trusted.
inline JointTuning trusting()
{
  JointTuning t;
  t.wander = t.range_off = t.inflow = t.rotor_drag = 0;
  t.push = t.uav_push = t.uav_force = t.load_force = 0.2, t.cell = 0.05;
  return t;
}

/// JointPair: a JointFilter that doubts everything, and beside it one that trusts the file and the fixes. The second knows the load better as long as it is right, and
/// is far off when it is not; which of the two is the case, their surprise at the same samples says. In doubt the first one is believed.
class JointPair
{
public:
  explicit JointPair(const Vehicle& vehicle) : doubts_(vehicle), trusts_(vehicle, trusting()) {}

  void step(const Tick& tick)
  {
    const double dt = std::clamp(tick.time - doubts_.time(), 0.0, 0.1), before = trusts_.surprise() - doubts_.surprise();
    doubts_.step(tick);
    evidence_ *= std::exp(-dt / kForget);
    if (!doubts_.formation()) {
      trusts_.step(tick);
      evidence_ = share_ = 0, wrong_ = false;
      return;
    }
    if (wrong_) {  // it rests until that is half forgotten, and then goes on from where the other one is
      if (evidence_ > -0.5 * kMost) {
        trusts_.follow(doubts_), wrong_ = false;
      }
    } else {
      trusts_.step(tick);
      const double more = trusts_.surprise() - doubts_.surprise() - before;
      evidence_ = std::clamp(evidence_ - (trusts_.formation() && std::isfinite(more) ? more : kMost) / 2, -kMost, kMost);
      wrong_ = evidence_ <= -kMost;
    }
    // both have the same noise in what is counted here, so a trust that is right gains little, and one that is wrong loses much
    share_ += std::clamp((!wrong_ && evidence_ > -0.25 * kMost ? 1.0 : 0.0) - share_, -dt / kOver, dt / kOver);
  }

  double  time() const { return doubts_.time(); }
  double  share() const { return share_; }  ///< of the trusting one
  Outside outside() const
  {
    const Outside a = doubts_.outside(), b = trusts_.outside();
    return {(1 - share_) * a.load_mass + share_ * b.load_mass, (1 - share_) * a.wind + share_ * b.wind};
  }
  std::optional<State> formation() const
  {
    auto       a = doubts_.formation();
    const auto b = share_ > 0 ? trusts_.formation() : std::nullopt;
    if (a && b) {
      const double sign = a->segment<4>(at::attitude).dot(b->segment<4>(at::attitude)) < 0 ? -1.0 : 1.0;
      const Eigen::Vector4d turn = (1 - share_) * a->segment<4>(at::attitude) + sign * share_ * b->segment<4>(at::attitude);
      *a = (1 - share_) * *a + share_ * *b;
      a->segment<4>(at::attitude) = turn;
      normalize(*a);
    }
    return a;
  }
  Learnt learnt() const
  {
    Learnt       a = doubts_.learnt();
    const double s = trusts_.formation() ? share_ : 0.0;
    if (s > 0) {
      const Learnt b = trusts_.learnt();
      const auto   mix = [s](auto& to, const auto& other) { to = (1 - s) * to + s * other; };
      for (int i = 0; i < 4; ++i) {
        mix(a.uavs[i].position, b.uavs[i].position), mix(a.uavs[i].velocity, b.uavs[i].velocity), mix(a.uavs[i].rate, b.uavs[i].rate);
        a.uavs[i].attitude = a.uavs[i].attitude.slerp(s, b.uavs[i].attitude);
        mix(a.tension[i], b.tension[i]), mix(a.length[i], b.length[i]), mix(a.uav_push[i], b.uav_push[i]), mix(a.strength[i], b.strength[i]);
      }
      mix(a.give, b.give), mix(a.push, b.push);
      a.deviation = std::sqrt(this->placeCovariance().trace());
    }
    return a;
  }
  /// Of the load's place, m^2: of both, and of how far they are apart.
  Eigen::Matrix3d placeCovariance() const
  {
    const Vec3 off = doubts_.estimate().load.position - trusts_.estimate().load.position;
    const auto of = [](const JointFilter& f) { return Eigen::Matrix3d(f.covariance().block<3, 3>(JointFilter::Is::load, JointFilter::Is::load)); };
    return (1 - share_) * of(doubts_) + share_ * of(trusts_) + share_ * (1 - share_) * off * off.transpose();
  }
  const JointFilter& doubts() const { return doubts_; }
  const JointFilter& trusts() const { return trusts_; }

private:
  static constexpr double kMost = 40.0;     ///< the evidence that is kept
  static constexpr double kForget = 20.0;  ///< s
  static constexpr double kOver = 0.2;     ///< s, from one to the other

  JointFilter doubts_, trusts_;
  double      evidence_{0}, share_{0};
  bool        wrong_{false};
};

}  // namespace slung_load::lab
