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

#include <array>
#include <cmath>
#include <optional>

namespace slung_load {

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
};

/// What the filter knows besides the formation.
struct Learnt
{
  std::array<UavState, 4> uavs;
  std::array<double, 4>   tension;       ///< N, of its cable
  std::array<double, 4>   length;        ///< m, of each cable without a pull
  double                  give;          ///< m/N, of a cable
  Vec3                    push;          ///< on the load, that nothing else explains, N, world
  std::array<Vec3, 4>     uav_push;      ///< on each aircraft, that thrust, cable and the drag of the file do not explain, N, world
  std::array<double, 4>   strength;      ///< of the rotors, over that of the file
  double                  deviation;     ///< m, of the load's place, as the filter has it: the RMS of the three axes together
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

  void step(const Tick& tick);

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
  void follow(const JointFilter& other);
  /// How often each was found wrong: four cells, the load, four aircraft.
  const std::array<int, 9>& blamed() const { return blamed_; }

  Learnt learnt() const;

  std::optional<State> formation() const;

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
  Line line(int i) const;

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
  static Eigen::Matrix3d cross(const Vec3& v);

  // ---- what is heard
  struct Heard
  {
    bool   imu{false}, rotors{false}, cell{false};
    Imu    sample{};
    double jump{0}, tension_jump{0};  ///< m/s^2, N: from the sample before to this one, of which nobody knows when between them it was
    double thrust{0}, spin{0}, tension{0};  ///< N as the file has it; sum of the speeds over that of hover; N
    double last_tension{0};
  };

  void hear(const Tick& tick, double dt);

  /// The part of a jump from one sample to the next that is more than noise of @p loud makes, and by which it may be wrong.
  static double unsure(double jump, double loud);

  /// While all stands still, one sample differs from the next by noise only.
  void loud(int i, const Imu& before, const Imu& now, double dt);
  double accelerometerNoise(int i) const;
  double gyroNoise(int i) const;

  // ---- the start
  bool start(const Tick& tick);

  /// That guess is right for a formation that is alike on all sides. For any other: where cables of these lengths, with the pulls that the cells say, hold a load at rest.
  void hang();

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
  static void add(double* __restrict to, const double* __restrict from, const Eigen::Matrix3d& by);

  /// @p m, of kErrors columns, by the slopes: m F^T.
  template<int Rows>
  static void turnColumns(double* m, const Slopes& f);

  /// Rounding makes the two halves of the covariance drift apart, and what they differ by grows until a variance is negative. Now and then they are made one again.
  void even();

  /// @p n errors from @p first on forget what they were by @p keep, and are @p most in the long run.
  void fade(int first, int n, double keep, double most);

  void predict(double dt);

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
  void expect(Said<M>& s) const;

  /// @p sure: the inverse of the whole spread.
  template<int M>
  void take(const Said<M>& s, const Eigen::Matrix<double, M, M>& sure);

  /// How little it expected this, before anything is made uncertain: minus twice the logarithm of its likelihood.
  template<int M>
  void tally(const Said<M>& s);

  /// Takes them in. What is more than @p most deviations off counts as if it were that far off: it still pulls, for the estimate may be what is wrong.
  template<int M>
  void correct(Said<M>& s, const std::array<double, M>& most, bool counts = false);

  void move();

  static Eigen::Matrix3d dragSlope(double half, const Vec3& against);

  void forces(double dt);

  /// Which one error would explain what does not fit, over the last tenth of a second: a cell, a push on the load, or a push on an aircraft (which makes that
  /// aircraft's own idea of its tension wrong). The best of them is made uncertain, at once: a push that is
  /// taken in before it is known for one ends up in the load's mass. What it then turns out to be, the filter finds.
  bool weigh(const Eigen::Matrix<double, 7, 1>& said, const Eigen::Matrix<double, 7, 7>& sure, const std::array<Line, 4>& lines, double dt,
             Said<7>& all);

  void fixes(const Tick& tick);

  void cables(const Tick& tick);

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

/// For a load large enough to be a sail, in a room: the jets above it shake it with some newtons, and there is hardly a wind. Tuned for outside, the filter takes such a push
/// for a storm of 20 m/s, which the aircraft would have to feel as well.
inline JointTuning indoors()
{
  JointTuning t;
  t.wind.setConstant(0.5), t.push = 4.0;
  return t;
}

/// What a world looks like in which the file and the fixes can be trusted.
inline JointTuning trusting(JointTuning t = {})
{
  t.wander = t.range_off = t.inflow = t.rotor_drag = 0;
  t.push = t.uav_push = t.uav_force = t.load_force = 0.2, t.cell = 0.05;
  return t;
}

/// JointPair: a JointFilter that doubts everything, and beside it one that trusts the file and the fixes. The second knows the load better as long as it is right, and
/// is far off when it is not; which of the two is the case, their surprise at the same samples says. In doubt the first one is believed.
class JointPair
{
public:
  explicit JointPair(const Vehicle& vehicle, const JointTuning& tuning = {}) : doubts_(vehicle, tuning), trusts_(vehicle, trusting(tuning)) {}

  void step(const Tick& tick);

  double  time() const { return doubts_.time(); }
  double  share() const { return share_; }  ///< of the trusting one
  Outside outside() const;
  std::optional<State> formation() const;
  Learnt learnt() const;
  /// Of the load's place, m^2: of both, and of how far they are apart.
  Eigen::Matrix3d placeCovariance() const;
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

}  // namespace slung_load
