#pragma once

/// @file
/// Two laws in one. Beneath: a feedback law on the whole formation (LQR along the plan) that knows what a slack cable is.
/// Above, on the same thread: a planner that flies ahead some hundreds of times, in a model whose cables only pull, with this
/// feedback law in the loop, and moves the law's reference so that the flight ahead is a better one. Its work is cut into
/// pieces of one millisecond.

#include "law.h"
#include "sampling_model.h"

#include <algorithm>
#include <cstdlib>
#include <memory>
#include <numbers>
#include <random>
#include <vector>

namespace slung_load::lab {

struct SamplingSettings
{
  ahead::Tuning tuning{};
  double load_p{400}, load_v{4}, load_q{2}, load_w{0.05}, uav_p{4}, uav_v{1}, force{0.002};
  bool   sample{true};
  bool   choose{true};      ///< the planner may also have the law look away from the load
  bool   ahead_wind{true};  ///< the mass and the wind ahead count in the feedback law
  bool   lean{true};        ///< the whole formation leans against the wind and pulls for the mass that is there
  int    lean_side{100};    ///< knots before and after, over which the leaning is smoothed
  bool   own_wind{true};    ///< found by the aircraft, else what the load's estimator says
  double internal_rate{3.0};    ///< 1/s
  double rotor_drag_off{0.4};  ///< N s/m, how much rotor drag is likely: a wind and a drag look alike in hover
  double load_wind{10};     ///< N, how little counts what pushes the load beside what is known; 0: not at all
  double air_noise{10};     ///< N, of one sample: far more than the sensors', for the errors of a second are alike
  bool   own_mass{true};
  double mass_time{4.0};    ///< s, over which the mass is found once it is known; at first it goes faster
  double doubt{1.0};        ///< 1/s, by which the trust in the load's place goes while it flies unseen
  double watch{2.2};        ///< N, by which a load cell may change against what its aircraft feels; 0: it is always believed
  double trust_most{1.0};   ///< 0: nobody looks at the load, each aircraft flies its own part of the plan
  double hold{50};          ///< N/m, by which a taut cable draws the estimate of the load
  int    batches{1};        ///< of 16 flights, in each step
  double knot{0.2}, horizon{1.2}, spread{0.6};
  double calm{0.06};        ///< a flight ahead that costs less than that is left as it is
  double shape{0.1};        ///< what it costs that an aircraft is not where it should be around the load
  double margin{0.05};      ///< by which part a plan has to be better than none

  /// NAME=value pairs in $SAMPLING, to tune without compiling.
  static SamplingSettings fromEnvironment()
  {
    SamplingSettings s;
    const auto       read = [](const char* name, auto& value) {
      if (const char* text = std::getenv(name)) {
        value = static_cast<std::remove_reference_t<decltype(value)>>(std::atof(text));
      }
    };
    read("S_LOAD_P", s.load_p), read("S_LOAD_V", s.load_v), read("S_LOAD_Q", s.load_q), read("S_LOAD_W", s.load_w), read("S_UAV_P", s.uav_p);
    read("S_UAV_V", s.uav_v), read("S_FORCE", s.force), read("S_SAMPLE", s.sample), read("S_CHOOSE", s.choose), read("S_WIND", s.ahead_wind), read("S_BATCHES", s.batches);
    read("S_KNOT", s.knot), read("S_HORIZON", s.horizon), read("S_SPREAD", s.spread), read("S_MARGIN", s.margin);
    read("S_SLACK_P", s.tuning.slack_p), read("S_SLACK_V", s.tuning.slack_v), read("S_FREE", s.tuning.free_room);
    read("S_ROOM", s.tuning.taut_room), read("S_BAND", s.tuning.band), read("S_FOLLOW", s.tuning.follow), read("S_UP", s.tuning.up_least);
    read("S_LEAN", s.lean), read("S_OWN_WIND", s.own_wind), read("S_AIR_NOISE", s.air_noise), read("S_INTERNAL_RATE", s.internal_rate), read("S_DRAG_OFF", s.rotor_drag_off), read("S_LOAD_WIND", s.load_wind), read("S_INTERNAL", s.tuning.internal), read("S_ASIDE", s.tuning.aside_most), read("S_SIDE", s.lean_side), read("S_OWN_MASS", s.own_mass), read("S_MASS_TIME", s.mass_time), read("S_HOLD", s.hold), read("S_WATCH", s.watch), read("S_TRUST", s.trust_most), read("S_DOUBT", s.doubt), read("S_TORQUE", s.tuning.torque_most), read("S_CALM", s.calm), read("S_SHAPE", s.shape), read("S_CLOSING", s.tuning.closing), read("S_TILT", s.tuning.tilt), read("S_TILT_RATE", s.tuning.tilt_rate);
    return s;
  }
};

/// The plan every 10 ms, as whole bodies, with the gains of the LQR along it.
class Track
{
public:
  static constexpr double kGrid = 0.01;
  using Mat = Eigen::Matrix<float, ahead::kN, ahead::kN>;
  using Big = Eigen::Matrix<double, ahead::kN, ahead::kN>;
  using In = Eigen::Matrix<double, ahead::kN, ahead::kM>;
  using Push = Eigen::Matrix<double, ahead::kN, 3>;

  struct Ahead  ///< for the disturbance that is seen coming
  {
    Mat                                            closed;  ///< (A - B K)^T
    Eigen::Matrix<float, ahead::kN, 3>             felt;    ///< P E
    Eigen::Matrix<float, ahead::kM, ahead::kN>     answer;  ///< H^-1 B^T
  };

  void make(const Vehicle& vehicle, const Plan& plan, const SamplingSettings& settings, const ahead::Air& still)
  {
    const long knots = std::lround(plan.duration() / kGrid) + 1;
    wishes_.assign(knots, {}), ahead_.assign(knots, {});
    std::array<WholeBody, 4> bodies{WholeBody(vehicle), WholeBody(vehicle), WholeBody(vehicle), WholeBody(vehicle)};
    for (int i = 0; i < 4; ++i) {
      bodies[i].follow(ownPath(vehicle, plan, 0.0, i));
    }
    // the plan has a state every 0.05 s: between them the load flies as smoothly as the hooks do
    HookTrajectory load{0.0, FormationMpc::kStep, {}};
    for (long k = 0; k <= std::max(1L, std::lround(plan.duration() / load.step)); ++k) {
      const State x = plan.state(static_cast<double>(k) * load.step), dx = FormationMpc::derivative(x, Input::Zero(), vehicle.still());
      load.knots.push_back({part(x, at::position), part(x, at::velocity), part(dx, at::velocity), Vec3::Zero()});
    }
    for (long k = 0; k < knots; ++k) {
      const double t = static_cast<double>(k) * kGrid;
      State        x = plan.state(t);
      normalize(x);
      const auto   smooth = load.at(t);
      ahead::Wish& r = wishes_[k];
      r.p = smooth.position, r.v = smooth.velocity, r.acc = smooth.acceleration, r.w = part(x, at::body_rate), r.q = attitude(x);
      for (int i = 0; i < 4; ++i) {
        const Motion m = bodies[i].at(t);
        // the file's stiffness is the least that a cable has
        const double less = 1 / vehicle.cable_stiffness - 1 / still.stiffness;
        r.a[i] = {m.centre + less * m.pull, m.velocity, m.acceleration, m.up, m.rate, m.spin_up, m.pull};
      }
      r.gain = none_.data();
    }
    this->gains(ahead::Rig(vehicle), settings, still);
  }

  long last() const { return static_cast<long>(wishes_.size()) - 1; }
  const ahead::Wish& at(long k) const { return wishes_[std::clamp(k, 0L, last())]; }
  const Ahead&       ahead(long k) const { return ahead_[std::clamp(k, 0L, last())]; }

private:
  static ahead::World<double> moved(const ahead::Rig& rig, const ahead::Wish& r, const Eigen::Matrix<double, ahead::kN, 1>& e)
  {
    using V = ahead::V3<double>;
    const auto           get = [&](int at) { return V{e[at], e[at + 1], e[at + 2]}; };
    ahead::World<double> s;
    s.p = V::of(r.p) + get(0), s.v = V::of(r.v) + get(3), s.w = V::of(r.w) + get(9);
    s.q = ahead::Turn<double>{r.q.w(), r.q.x(), r.q.y(), r.q.z()}.spun(get(6) * 0.5);
    for (int i = 0; i < 4; ++i) {
      const auto& o = r.a[i];
      const int   at = 12 + 16 * i;
      auto&       a = s.a[i];
      a.p = V::of(o.c) + get(at), a.v = V::of(o.v) + get(at + 3), a.u = V::of(o.up) + get(at + 6), a.w = V::of(o.rate) + get(at + 9);
      a.u = a.u * (1 / a.u.norm());
      a.w -= a.u * a.w.dot(a.u);
      a.f = (rig.m * (o.acc + Vec3(0, 0, rig.g)) - o.pull).norm() + e[at + 12];
      a.t = V::of(Vec3(rig.inertia * o.spin_up + rig.lever * o.up.cross(o.pull))) + get(at + 13);
    }
    return s;
  }

  void gains(const ahead::Rig& rig, const SamplingSettings& settings, const ahead::Air& still)
  {
    using Err = Eigen::Matrix<double, ahead::kN, 1>;
    using namespace ahead;
    Err q = Err::Zero();
    q.segment<3>(0).setConstant(settings.load_p), q.segment<3>(3).setConstant(settings.load_v);
    q.segment<3>(6).setConstant(settings.load_q), q.segment<3>(9).setConstant(settings.load_w);
    for (int i = 0; i < 4; ++i) {
      q.segment<3>(12 + 16 * i).setConstant(settings.uav_p), q.segment<3>(15 + 16 * i).setConstant(settings.uav_v);
    }
    Shift<double> none{};
    none.look = 1;
    Tuning        tuning = settings.tuning;
    tuning.follow = false;
    tuning.internal = 0;
    constexpr int kSub = 4;
    const auto    fly = [&](long k, const Err& e, int input, double du, int push, double dd) {
      Wish r = at(k);
      if (input >= 0) {
        r.more[input] = static_cast<float>(du);
      }
      Air air = still;
      if (push >= 0) {
        air.load_push[push] = dd;
      }
      World<double> s = moved(rig, r, e);
      for (int n = 0; n < kSub; ++n) {
        const auto seen = look(rig, air, s);
        move(rig, air, s, decide(rig, tuning, r, s, none, seen.cables, air), seen.cables, seen.arms, kGrid / kSub);
      }
      const Wish&                   to = at(k + 1);
      std::array<V3<double>, 4>     ep, ev;
      for (int i = 0; i < 4; ++i) {
        ep[i] = s.a[i].p - V3<double>::of(to.a[i].c), ev[i] = s.a[i].v - V3<double>::of(to.a[i].v);
      }
      return errorsOf(rig, to, s, s.p - V3<double>::of(to.p), s.v - V3<double>::of(to.v), ep, ev);
    };
    const auto column = [&](long k, int state, int input, int push, double h) {
      Err e = Err::Zero();
      if (state >= 0) {
        e[state] = h;
      }
      const auto plus = fly(k, e, input, h, push, h), minus = fly(k, -e, input, -h, push, -h);
      Err        d;
      for (int n = 0; n < kN; ++n) {
        d[n] = (plus[n] - minus[n]) / (2 * h);
      }
      return d;
    };
    Big  p = q.asDiagonal(), a;
    In   b;
    Push w;
    const auto linearise = [&](long k) {
      for (int n = 0; n < kN; ++n) {
        a.col(n) = column(k, n, -1, -1, 1e-5);
      }
      for (int n = 0; n < kM; ++n) {
        b.col(n) = column(k, -1, n, -1, 1e-2);
      }
      for (int n = 0; n < 3; ++n) {
        w.col(n) = column(k, -1, -1, n, 1e-2);
      }
    };
    Eigen::Matrix<double, kM, kN> gain;
    const auto                    back = [&](long k, bool keep) {
      const In pb = p * b;
      Eigen::Matrix<double, kM, kM> h = b.transpose() * pb;
      h.diagonal().array() += settings.force;
      const Eigen::LLT<Eigen::Matrix<double, kM, kM>> solve(h);
      const Big pa = p * a;
      gain = solve.solve(b.transpose() * pa);
      if (keep) {
        const Big closed = a - b * gain;
        ahead_[k].closed = closed.transpose().cast<float>();
        ahead_[k].felt = (p * w).cast<float>();
        ahead_[k].answer = solve.solve(b.transpose()).cast<float>();
      }
      p = a.transpose() * pa - gain.transpose() * h * gain;
      p.diagonal() += q;
      p = (0.5 * (p + p.transpose())).eval();
    };
    linearise(last());
    for (int n = 0; n < 500; ++n) {
      back(last(), n == 499);
    }
    gains_.resize(wishes_.size());
    gains_[last()] = gain.cast<float>();
    for (long k = last() - 1; k >= 0; --k) {
      linearise(k);
      back(k, true);
      gains_[k] = gain.cast<float>();
    }
    for (long k = 0; k <= last(); ++k) {
      wishes_[k].gain = gains_[k].data();
    }
  }

  using Gain = Eigen::Matrix<float, ahead::kM, ahead::kN, Eigen::RowMajor>;
  std::vector<ahead::Wish> wishes_;
  std::vector<Ahead>       ahead_;
  std::vector<Gain>        gains_;
  Gain                     none_{Gain::Zero()};
};

/// The reference's shift as cubic B-splines of time, one for each mode: the formation as a whole along x, y and z, wider, and
/// leaning about x and y.
struct Spline
{
  static constexpr int kModes = 6, kPoints = 12;
  using Points = std::array<std::array<float, kPoints>, kModes>;  ///< point j counts most at (j - 1) knots after the first

  /// The weights of four points at the part @p s of a span of @p h seconds, for the value and its first two derivatives.
  static void weights(double s, double h, float (&w)[3][4])
  {
    const double r = 1 - s;
    const double value[4] = {r * r * r / 6, (3 * s * s * s - 6 * s * s + 4) / 6, (-3 * s * s * s + 3 * s * s + 3 * s + 1) / 6, s * s * s / 6};
    const double rate[4] = {-r * r / 2, (3 * s * s - 4 * s) / 2, (-3 * s * s + 2 * s + 1) / 2, s * s / 2};
    const double bend[4] = {r, 3 * s - 2, 1 - 3 * s, s};
    for (int j = 0; j < 4; ++j) {
      w[0][j] = static_cast<float>(value[j]), w[1][j] = static_cast<float>(rate[j] / h), w[2][j] = static_cast<float>(bend[j] / (h * h));
    }
  }

  template <class T>
  static ahead::Shift<T> shift(const std::array<Vec3, 4>& out, const std::array<std::array<T, kModes>, 3>& m, T look)
  {
    ahead::Shift<T> s;
    s.look = look;
    s.p = {m[0][0], m[0][1], m[0][2]}, s.v = {m[1][0], m[1][1], m[1][2]}, s.a = {m[2][0], m[2][1], m[2][2]};
    for (int i = 0; i < 4; ++i) {
      const T    x = ahead::num<T>(out[i].x()), y = ahead::num<T>(out[i].y());
      const auto own = [&](const std::array<T, kModes>& n) { return ahead::V3<T>{x * n[3], y * n[3], x * n[4] + y * n[5]}; };
      s.up[i] = own(m[0]), s.uv[i] = own(m[1]), s.ua[i] = own(m[2]);
    }
    return s;
  }
};

/// Flies ahead in lanes.
class Scout
{
public:
  static constexpr int kLanes = 16;
  using F = float __attribute__((ext_vector_type(kLanes)));
  using Points = std::array<std::array<F, Spline::kPoints>, Spline::kModes>;

  struct Course  ///< one step of the horizon, the same for all lanes
  {
    const ahead::Wish* wish;  ///< with `more` from elsewhere
    int                span;
    float              weights[3][4];
  };

  static F fly(const ahead::Rig& rig, const ahead::Tuning& tuning, const ahead::Air& air, const std::array<Vec3, 4>& out, const ahead::World<double>& from,
               const std::vector<Course>& course, double dt, const Points& points, const F& look_at, double shape)
  {
    using namespace ahead;
    World<F>   s = spread(from);
    F          cost = 0.0f;
    const F    h = static_cast<float>(dt), one = 1.0f, zero = 0.0f;
    for (size_t n = 0; n < course.size(); ++n) {
      const Course&                               c = course[n];
      std::array<std::array<F, Spline::kModes>, 3> m;
      for (int d = 0; d < 3; ++d) {
        for (int j = 0; j < Spline::kModes; ++j) {
          const auto& p = points[j];
          m[d][j] = p[c.span] * c.weights[d][0] + p[c.span + 1] * c.weights[d][1] + p[c.span + 2] * c.weights[d][2] + p[c.span + 3] * c.weights[d][3];
        }
      }
      const auto seen = look(rig, air, s);
      const auto command = decide(rig, tuning, *c.wish, s, Spline::shift<F>(out, m, look_at), seen.cables, air);
      move(rig, air, s, command, seen.cables, seen.arms, dt);

      const V3<F> off = s.p - V3<F>::of(c.wish->p);
      const F     far = off.norm();
      F           now = far * far / (far + 0.2f) * 2.0f;  // square when near, linear when far
      for (int i = 0; i < 4; ++i) {
        const Craft<F>& a = s.a[i];
        const F         over = most(zero, 0.2f - a.u.z), snap = most(zero, seen.cables[i].tension - 60.0f) * 0.03f;
        const F         near = most(zero, 0.9f - (a.p - s.p).norm());
        now += over * over * 60.0f + snap * snap + near * near * 40.0f;
        // the aircraft around the load as planned: without it a loop may become a flight in which the load slips past below them
        const F other = (a.p - s.p - V3<F>::of(c.wish->a[i].c - c.wish->p)).norm();
        now += other * other / (other + 0.5f) * static_cast<float>(shape);
        for (int j = i + 1; j < 4; ++j) {
          const F close = most(zero, 0.88f - (a.p - s.a[j].p).norm());  // the plan itself comes to 0.9, and rotors touch at 0.73
          now += close * close * 200.0f;
        }
      }
      cost += now * h;
      if (n + 1 == course.size()) {
        cost += (far * far / (far + 0.2f) + (s.v - V3<F>::of(c.wish->v)).norm() * 0.15f) * 0.6f;
      }
    }
    for (const auto& mode : points) {
      for (const F& p : mode) {
        cost += p * p * 0.002f;
      }
    }
    // a flight that is no number is no good
    for (int l = 0; l < kLanes; ++l) {
      if (!std::isfinite(cost[l])) {
        cost[l] = 1e9f;
      }
    }
    (void)one;
    return cost;
  }

  static ahead::World<F> spread(const ahead::World<double>& s)
  {
    const auto       v = [](const ahead::V3<double>& a) { return ahead::V3<F>{F(float(a.x)), F(float(a.y)), F(float(a.z))}; };
    ahead::World<F> r;
    r.p = v(s.p), r.v = v(s.v), r.w = v(s.w);
    r.q = {F(float(s.q.w)), F(float(s.q.x)), F(float(s.q.y)), F(float(s.q.z))};
    for (int i = 0; i < 4; ++i) {
      r.a[i] = {v(s.a[i].p), v(s.a[i].v), v(s.a[i].u), v(s.a[i].w), F(float(s.a[i].f)), v(s.a[i].t)};
    }
    return r;
  }
};

class Sampling final : public Law
{
public:
  explicit Sampling(SamplingSettings settings = SamplingSettings::fromEnvironment()) : set_(settings) {}

  void begin(const Vehicle& vehicle, const Plan& plan, double start) override
  {
    vehicle_ = vehicle, start_ = start, k_ = 0;
    rig_ = std::make_unique<ahead::Rig>(vehicle);
    air_ = {vehicle.load_mass, 0.5 * vehicle.air_density * vehicle.load_area, 0.5 * vehicle.air_density * vehicle.uav_area};
    track_.make(vehicle, plan, set_, air_);
    for (int i = 0; i < 4; ++i) {
      out_[i] = Vec3(vehicle.load_hooks[i].x(), vehicle.load_hooks[i].y(), 0).normalized();
    }
    steps_ = static_cast<int>(std::lround(set_.horizon / Track::kGrid));
    course_wishes_.resize(steps_ + 1);
    course_.resize(steps_);
    std::mt19937                    random(7);
    std::normal_distribution<float> normal;
    normals_.resize(1 << 16);
    std::ranges::generate(normals_, [&] { return normal(random); });
    points_ = {}, look_ = 1;
    factor_.fill(1.0), push_.fill(Vec3::Zero()), seen_ = false, weighed_ = 0, cell_less_.fill(0);
    air_x_ << 0, 0, 0, 0, 0, 1, 1, 1, 1;
    air_p_.setZero();
    air_p_.diagonal() << 25, 25, 0.25, std::pow(set_.rotor_drag_off, 2), 0.01, 0.0025, 0.0025, 0.0025, 0.0025;
  }

  Thrusts step(const Sight& given) override
  {
    Sight sight = given;
    if (set_.watch > 0) {
      this->doubt(sight);
    }
    this->estimate(sight);
    if (!seen_) {
      return last_;
    }
    const double since = sight.time - start_;
    const long   knot = std::lround(std::floor(since / Track::kGrid + 1e-6));
    if (set_.lean) {
      this->leanAhead(knot);
    }
    if (set_.ahead_wind) {
      this->lookAhead(knot);
    }
    if (set_.sample) {
      this->plan(since, knot);
    }
    ahead::Wish now = this->wish(knot);
    this->between(now, since, knot);
    const auto command = ahead::decide(*rig_, set_.tuning, now, world_, this->shiftAt(since), cables_, air_);
    // A load that has flown while its estimator was silent is somewhere else than it is thought to be; once all cables pull it is found again.
    const bool heard = sight.time - sight.formation_time < 0.1;
    this->breaks(sight, heard);
    air_.trust = std::clamp(air_.trust + 0.001 * (heard ? 5.0 : command.taut > 0.95 ? 1.0 : -set_.doubt * (1 - command.taut)), 0.0, set_.trust_most);
    air_.internal = std::clamp(air_.internal + 0.001 * set_.internal_rate * command.taut * command.against, -8.0, 8.0);
    for (int i = 0; i < 4; ++i) {
      last_[i] = this->rotors(sight.own[i], command, i);
    }
    ++k_;
    return last_;
  }

  // to look into it
  const ahead::World<double>& world() const { return world_; }
  const ahead::Air&           air() const { return air_; }
  double                      idle() const { return idle_most_; }
  double                      cellsOff() const { return off_most_; }
  double                      gained() const { return gained_; }
  ahead::Shift<double>        shiftAt(double since) const
  {
    std::array<std::array<double, Spline::kModes>, 3> m{};
    if (set_.sample) {
      const double place = std::max(0.0, (since - points_start_) / set_.knot);
      const int    span = std::min(static_cast<int>(place), Spline::kPoints - 4);
      float        w[3][4];
      Spline::weights(std::min(1.0, place - span), set_.knot, w);
      for (int d = 0; d < 3; ++d) {
        for (int j = 0; j < Spline::kModes; ++j) {
          for (int n = 0; n < 4; ++n) {
            m[d][j] += w[d][n] * points_[j][span + n];
          }
        }
      }
    }
    return Spline::shift<double>(out_, m, set_.sample ? look_ : 1.0);
  }

private:
  /// A cable that is longer than it can be and does not pull has broken, and an aircraft on its back is lost. Then nothing planned for four
  /// holds any more: each aircraft that is left flies its own part of the plan, and the load hangs on what there is.
  void breaks(const Sight& sight, bool heard)
  {
    for (int i = 0; i < 4 && seen_ && sight.time > start_; ++i) {
      const bool gone = (heard && cables_[i].length > rig_->length + 0.2 && cables_[i].tension < 1.0) || world_.a[i].u.z < -0.3;
      broken_[i] = gone ? broken_[i] + 1 : (broken_[i] > 60 ? broken_[i] : 0);
      // its aircraft follows the load, so it may never get that far away: a cable as long as a taut one that pulls nothing, again and again
      idle_[i] += 0.001 * (heard && cables_[i].tension < 1.0 && cables_[i].length > rig_->length ? 1.0 : -idle_[i] / 2.0);
      idle_most_ = std::max(idle_most_, idle_[i]);
      if (idle_[i] > 0.5) {
        broken_[i] = 61;
      }
      if (broken_[i] > 60) {
        air_.whole[i] = world_.a[i].u.z < -0.3 ? air_.whole[i] : 0.0;
        set_.trust_most = 0, air_.alone = true;
      }
    }
  }

  /// A load cell that begins to lie: what it says and what the accelerometer of its aircraft feels of the cable differ by another
  /// amount than they did for seconds. It is not listened to again, nor is the load's estimator, which goes on believing it.
  void doubt(Sight& sight)
  {
    constexpr double kDt = 0.001, kQuick = 0.2, kSlow = 4.0;
    for (int i = 0; i < 4 && seen_; ++i) {
      auto& cell = sight.own[i].tension;
      if (cell && !lies_[i]) {
        const auto&  a = world_.a[i];
        const auto   along = world_.p + world_.q * ahead::V3<double>::of(rig_->hooks[i]) - a.p + a.u * rig_->lever;
        const auto   air = ahead::airOnCraft(*rig_, air_, a);
        const Vec3   rest = sight.own[i].state.attitude * (vehicle_->uav_mass * sight.own[i].felt.accelerometer);
        const double felt = Vec3(along.x, along.y, along.z).normalized().dot(rest - Vec3(air.x, air.y, air.z) - a.f * Vec3(a.u.x, a.u.y, a.u.z));
        const double off = std::clamp(*cell - felt, -10.0, 10.0);
        off_quick_[i] += kDt / kQuick * (off - off_quick_[i]);
        off_slow_[i] += kDt / kSlow * (off - off_slow_[i]);
        off_most_ = std::max(off_most_, sight.time > start_ + 1.5 ? std::abs(off_quick_[i] - off_slow_[i]) : 0.0);
        lies_[i] = sight.time > start_ + 1.5 && std::abs(off_quick_[i] - off_slow_[i]) > set_.watch;
      }
      if (lies_[i]) {
        cell.reset();
        sight.formation_time = -1e9;
      }
    }
  }

  /// Where all is now. The aircraft say it themselves; the load is carried on by the pulls on it and drawn to its estimate,
  /// which is late, and at times not there at all.
  void estimate(const Sight& sight)
  {
    using V = ahead::V3<double>;
    constexpr double kDt = 0.001, kDraw = 0.03;
    const bool       heard = sight.formation.allFinite() && sight.formation.segment<4>(at::attitude).norm() > 0.5;
    if (!seen_ && !heard) {
      return;
    }
    const auto loadOf = [&](const State& x) {
      const Eigen::Quaterniond q = attitude(x).normalized();
      world_.p = V::of(part(x, at::position)), world_.v = V::of(part(x, at::velocity)), world_.w = V::of(part(x, at::body_rate));
      world_.q = {q.w(), q.x(), q.y(), q.z()};
    };
    const bool fresh = heard && sight.time - sight.formation_time < 0.1;
    if (!seen_) {
      loadOf(sight.formation);
    }
    if (heard && fresh) {
      if (!set_.own_mass) {
        air_.load_mass = std::clamp(sight.outside.load_mass, 0.3 * vehicle_->load_mass, 3 * vehicle_->load_mass);
      }
      if (!set_.own_wind) {
        air_.wind = sight.outside.wind;
      }
    }
    for (int i = 0; i < 4; ++i) {
      const Aircraft& a = sight.own[i];
      const auto&     x = a.state;
      const Vec3      up = x.attitude * Vec3::UnitZ(), rate = x.attitude * x.rate;
      Rotors          given;
      for (int r = 0; r < 4; ++r) {
        given[r] = factor_[i] * vehicle_->thrustOf(a.felt.rotor_speeds[r]);
      }
      const Eigen::Vector4d w = wrench(*vehicle_, given);
      world_.a[i] = {V::of(x.position), V::of(x.velocity), V::of(up), V::of(rate - rate.dot(up) * up), w[0], V::of(x.attitude * Vec3(w[1], w[2], 0))};
    }
    auto                 seen = ahead::look(*rig_, air_, world_);
    std::array<V, 4>     on_load;  // the pulls that carry the load on here
    for (int i = 0; i < 4; ++i) {
      const auto&  a = world_.a[i];
      const V      along = world_.p + seen.arms[i] - a.p + a.u * rig_->lever;
      const double length = along.norm(), longer = length - rig_->length;
      const V      dir = along * (1 / length);
      double       newtons = 0;
      if (const auto& t = sight.own[i].tension) {
        newtons = std::max(0.0, *t);
      } else {  // the accelerometer feels the cable too, less exactly
        const auto air = ahead::airOnCraft(*rig_, air_, a);
        const Vec3 rest = sight.own[i].state.attitude * (vehicle_->uav_mass * sight.own[i].felt.accelerometer);
        newtons = Vec3(dir.x, dir.y, dir.z).dot(rest - Vec3(air.x, air.y, air.z) - a.f * Vec3(a.u.x, a.u.y, a.u.z));
        cell_less_[i] += 0.1 * (newtons - cell_less_[i]);
        newtons = longer > -0.08 ? std::max(0.0, cell_less_[i]) : 0.0;
      }
      seen.cables[i].pull = dir * newtons, seen.cables[i].tension = newtons;
      if (sight.own[i].tension) {
        this->learn(i, sight.own[i], Vec3(seen.cables[i].pull.x, seen.cables[i].pull.y, seen.cables[i].pull.z));
      }
      // a cable that pulls is as long as it is: that holds the load in its place while its own estimator is silent
      const V      speed = world_.v + (world_.q * world_.w).cross(seen.arms[i]) - a.v + a.w.cross(a.u) * rig_->lever;
      const double off = longer - newtons / air_.stiffness;
      double       hold = off > 0 || newtons > 1.0 ? set_.hold * off + 2 * 0.7 * std::sqrt(set_.hold * vehicle_->load_mass / 4) * speed.dot(dir) : 0.0;
      if (fresh) {
        hold = 0;
      }
      on_load[i] = dir * (newtons + hold);
    }
    if (set_.own_wind && sight.time > start_) {
      this->feelAir(sight, seen);
    }
    if (seen_) {  // one step of the load alone
      ahead::Command<double> idle{};
      const auto             crafts = world_.a;
      auto                   cables = seen.cables;
      for (int i = 0; i < 4; ++i) {
        cables[i].pull = on_load[i];
      }
      ahead::move(*rig_, air_, world_, idle, cables, seen.arms, kDt);
      world_.a = crafts;
    }
    past_[k_past_ % past_.size()] = {sight.time, world_.p, world_.v, world_.w, world_.q};
    if (fresh) {
      const long      back = std::clamp(std::lround((sight.time - sight.formation_time) / kDt), 0L, std::min(k_past_, static_cast<long>(past_.size()) - 1));
      const Past&     then = past_[(k_past_ - back) % past_.size()];
      const State&    x = sight.formation;
      const double    part_of = kDt / kDraw;
      const V         dp = (V::of(part(x, at::position)) - then.p) * part_of, dv = (V::of(part(x, at::velocity)) - then.v) * part_of,
              dw = (V::of(part(x, at::body_rate)) - then.w) * part_of;
      const Eigen::Quaterniond was(then.q.w, then.q.x, then.q.y, then.q.z);
      Eigen::Quaterniond       turn = was.conjugate() * attitude(x);
      const Vec3               half = (turn.w() < 0 ? -1.0 : 1.0) * part_of * turn.vec();
      this->weigh(dv * (kDraw / kDt), seen, sight);
      for (Past& p : past_) {
        p.p += dp, p.v += dv, p.w += dw, p.q = p.q.spun(V::of(half));
      }
      world_.p += dp, world_.v += dv, world_.w += dw, world_.q = world_.q.spun(V::of(half));
    }
    ++k_past_;
    cables_ = seen.cables;
    air_.push = push_;
    seen_ = true;
  }

  /// The mass of the load: with the wrong one the load gains another speed under the measured pulls than the one that is
  /// carried on here. The load's estimator knows the mass too, but needs a minute to find one that is far off.
  void weigh(const ahead::V3<double>& faster, const ahead::Seen<double>& seen, const Sight& sight)
  {
    constexpr double kDt = 0.001, kDraw = 0.03;
    Vec3             pull = Vec3::Zero();
    for (int i = 0; i < 4; ++i) {
      if (!sight.own[i].tension) {
        return;
      }
      pull -= Vec3(seen.cables[i].pull.x, seen.cables[i].pull.y, seen.cables[i].pull.z);
    }
    const Vec3 off(faster.x, faster.y, faster.z);
    load_pushed_ = air_.load_mass / kDraw * off, load_pull_ = pull;
    if (!set_.own_mass || pull.norm() < 8.0 || off.norm() > 0.4 || sight.time < start_) {
      return;  // a load that flies has no weight, and one that is pushed has none that counts
    }
    const double change = off.dot(pull) / (pull.squaredNorm() * kDraw);  // of 1 / mass
    weighed_ += kDt;
    air_.load_mass = std::clamp(1 / (1 / air_.load_mass + kDt / std::min(set_.mass_time, 0.3 + weighed_) * change), 0.3 * vehicle_->load_mass, 3 * vehicle_->load_mass);
  }

  /// The wind, how the rotors feel it, and how strong they are, from what pushes the aircraft: a filter over nine numbers that is
  /// told of one aircraft in each step. What is along a cable counts little, and nothing when its load cell is silent.
  void feelAir(const Sight& sight, const ahead::Seen<double>& seen)
  {
    using Nine = Eigen::Matrix<double, 9, 1>;
    constexpr double kEvery = 0.004;  // s, that an aircraft is told of
    const int        i = static_cast<int>(k_past_ % 4);
    const auto&      own = sight.own[i];
    const auto&      a = world_.a[i];
    const auto       d = world_.p + seen.arms[i] - a.p + a.u * rig_->lever;
    const Vec3       along = Vec3(d.x, d.y, d.z).normalized(), up(a.u.x, a.u.y, a.u.z), against = air_x_.head<3>() - own.state.velocity;
    double           bare = 0;  // N, by the file
    for (double speed : own.felt.rotor_speeds) {
      bare += vehicle_->thrustOf(speed);
    }
    const double speed = 4 * std::sqrt(bare / (rig_->m * rig_->g)), blown = against.dot(up);
    const Vec3   aside = against - blown * up;
    Vec3         rest = own.state.attitude * (vehicle_->uav_mass * own.felt.accelerometer) - air_x_[5 + i] * bare * up -
                air_.drag_uav * against.norm() * against - air_x_[3] * aside - air_x_[4] * speed * blown * up;
    rest -= own.tension.value_or(0.0) * along;
    if (!rest.allFinite()) {
      return;
    }
    Eigen::Matrix<double, 3, 9> by = Eigen::Matrix<double, 3, 9>::Zero();
    by.leftCols<3>() = (air_.drag_uav * against.norm() + air_x_[3]) * Eigen::Matrix3d::Identity() +
                       air_.drag_uav * against * against.transpose() / std::max(against.norm(), 0.1) + (air_x_[4] * speed - air_x_[3]) * up * up.transpose();
    by.col(3) = aside, by.col(4) = speed * blown * up, by.col(5 + i) = bare * up;
    // N: what one aircraft alone feels strongly is a knock, and no wind
    const Eigen::Matrix3d across = Eigen::Matrix3d::Identity() - along * along.transpose();
    const double          size = set_.air_noise * (1 + (across * rest).squaredNorm() / 16);
    const Eigen::Matrix3d noise = size * size * across + (own.tension ? std::pow(3 * size, 2) : 1e6) * along * along.transpose();
    air_p_.diagonal() += kEvery / 4 * (Nine() << 1.0, 1.0, 0.1, 1e-4, 1e-4, 1e-5, 1e-5, 1e-5, 1e-5).finished();
    const Eigen::Matrix<double, 9, 3> pb = air_p_ * by.transpose();
    const Eigen::Matrix3d             s = by * pb + noise;
    const Eigen::Matrix<double, 9, 3> k = pb * s.inverse();
    air_x_ += k * rest;
    air_p_ -= k * pb.transpose();
    if (set_.load_wind > 0 && load_pushed_) {  // the load feels the same wind, and has no rotors
      const Vec3            on = air_x_.head<3>() - Vec3(world_.v.x, world_.v.y, world_.v.z);
      const Eigen::Matrix3d of_wind = air_.drag_load * (on.norm() * Eigen::Matrix3d::Identity() + on * on.transpose() / std::max(on.norm(), 0.1));
      const Vec3            down = load_pull_.normalized();
      const Eigen::Matrix3d side = Eigen::Matrix3d::Identity() - down * down.transpose();
      const double          least = set_.load_wind * (1 + (side * *load_pushed_).squaredNorm() / 25);
      const Eigen::Matrix<double, 9, 3> w = air_p_.leftCols<3>() * of_wind.transpose();
      const Eigen::Matrix3d             t = of_wind * w.topRows<3>() + least * least * side + 1e6 * down * down.transpose();
      const Eigen::Matrix<double, 9, 3> l = w * t.inverse();
      air_x_ += l * *load_pushed_;
      air_p_ -= l * w.transpose();
      load_pushed_.reset();
    }
    air_p_ = (0.5 * (air_p_ + air_p_.transpose())).eval();
    air_x_.head<3>() = air_x_.head<3>().cwiseMax(-25.0).cwiseMin(25.0);
    air_x_[3] = std::clamp(air_x_[3], 0.0, 3.0), air_x_[4] = std::clamp(air_x_[4], 0.0, 1.0);
    air_.wind = air_x_.head<3>(), air_.rotor_drag = air_x_[3], air_.inflow = air_x_[4];
    for (int j = 0; j < 4; ++j) {
      air_x_[5 + j] = std::clamp(air_x_[5 + j], 0.7, 1.3);
      factor_[j] = air_x_[5 + j];
    }
  }

  /// How strong the rotors are, and what pushes the aircraft beyond the drag that is expected (UavController::learn).
  void learn(int i, const Aircraft& a, const Vec3& pull)
  {
    constexpr double kDt = 0.001;
    double           thrust = 0;
    for (double speed : a.felt.rotor_speeds) {
      thrust += vehicle_->thrustOf(speed);
    }
    const auto air = ahead::airOnCraft(*rig_, air_, world_.a[i]);
    const Vec3 rest = vehicle_->uav_mass * a.felt.accelerometer - a.state.attitude.conjugate() * (pull + Vec3(air.x, air.y, air.z));
    if (!rest.allFinite()) {
      return;
    }
    if (thrust > 10.0 && !set_.own_wind) {
      factor_[i] += kDt / 1.0 * (std::clamp(rest.z() / thrust, 0.8, 1.2) - factor_[i]);
    }
    const Vec3 push = a.state.attitude * (rest - Vec3(0, 0, factor_[i] * thrust));
    push_[i] += kDt / 0.3 * (push.cwiseMax(-8.0).cwiseMin(8.0) - push_[i]);
  }

  /// What is wanted at a knot, as far as it is known by now what the day is like.
  ahead::Wish wish(long knot) const
  {
    ahead::Wish w;
    if (const long n = knot - leaned_from_; set_.lean && n >= 0 && n < static_cast<long>(leaned_.size())) {
      w = leaned_[n];
    } else {
      w = track_.at(knot);
    }
    if (const long m = knot - more_from_; set_.ahead_wind && m >= 0 && !more_.empty()) {
      w.more = more_[std::min(m, static_cast<long>(more_.size()) - 1)];
    }
    return w;
  }

  /// The plan is made for the load of the file in still air. With another mass and in the wind the cables have to pull with
  /// another force on the load: the whole formation is turned about the load so that all cables share it as planned, none
  /// of them slack. At the top of a loop that force turns faster than the aircraft can: the turn is smoothed over a third of a
  /// second, where the force is large counting most, and the rest is for lookAhead(). Ten steps for all knots of the horizon.
  void leanAhead(long knot)
  {
    constexpr int    kAhead = 150, kEach = 50;
    const int        kSide = set_.lean_side, kAll = kAhead + 2 * kSide;
    constexpr double h = Track::kGrid;
    if (lean_at_ < 0) {
      lean_at_ = 0, lean_from_ = knot - 10;  // some before now, to take differences
      hooks_.resize(kAhead), leaned_next_.resize(kAhead), turns_.resize(kAll), rest_next_.resize(kAhead);
    }
    const Vec3 g(0, 0, rig_->g);
    const auto force = [&](const ahead::Wish& r) {
      const Vec3 against = air_.wind - r.v;
      return Vec3(air_.load_mass * (r.acc + g) - air_.drag_load * against.norm() * against);
    };
    const auto planned = [](const ahead::Wish& r) { return Vec3(-r.a[0].pull - r.a[1].pull - r.a[2].pull - r.a[3].pull); };
    for (int n = 0; n < kEach && lean_at_ < kAll + 2 * kAhead; ++n, ++lean_at_) {
      if (lean_at_ < kAll) {
        const ahead::Wish& r = track_.at(lean_from_ + lean_at_ - kSide);
        const Vec3         had = planned(r), needed = force(r);
        const double       weight = had.squaredNorm();
        const Eigen::AngleAxisd turn(Eigen::Quaterniond::FromTwoVectors(had, needed));
        turns_[lean_at_] << weight * turn.angle() * turn.axis(), weight * needed.norm() / had.norm(), weight;
        continue;
      }
      if (lean_at_ < kAll + kAhead) {  // where the hooks go
        const int                   k = lean_at_ - kAll;
        const ahead::Wish&          r = track_.at(lean_from_ + k);
        ahead::Wish&                w = leaned_next_[k];
        Eigen::Matrix<double, 5, 1> sum = Eigen::Matrix<double, 5, 1>::Zero();
        for (int j = -kSide; j <= kSide; j += kSide / 10) {
          sum += (1 + std::cos(std::numbers::pi * j / (kSide + 1))) * turns_[k + kSide + j];
        }
        const Vec3               by = sum.head<3>() / sum[4];
        const Eigen::Quaterniond turn(Eigen::AngleAxisd(by.norm(), by.norm() > 1e-9 ? Vec3(by.normalized()) : Vec3(Vec3::UnitX())));
        const double             more = sum[3] / sum[4];
        w = r;
        w.q = turn * r.q;
        for (int i = 0; i < 4; ++i) {
          const Vec3 hook = r.a[i].c - rig_->lever * r.a[i].up + r.a[i].pull / air_.stiffness;  // with a cable that does not stretch
          w.a[i].pull = more * (turn * r.a[i].pull);
          hooks_[k][i] = r.p + turn * (hook - r.p) - w.a[i].pull / air_.stiffness - (hook - r.a[i].pull / air_.stiffness);
        }
        rest_next_[k] = more * (turn * planned(r)) - force(r);
        continue;
      }
      constexpr int kWide = 5;  // the plan's own knots are that far apart: closer differences would show its corners
      const int     k = lean_at_ - kAll - kAhead, mid = std::clamp(k, kWide, kAhead - 1 - kWide);
      ahead::Wish&  w = leaned_next_[k];
      const ahead::Wish& r = track_.at(lean_from_ + k);
      for (int i = 0; i < 4; ++i) {
        const Vec3 &before = hooks_[mid - kWide][i], &here = hooks_[mid][i], &after = hooks_[mid + kWide][i];
        auto&       a = w.a[i];
        const auto& b = r.a[i];
        a.v = b.v + (after - before) / (2 * kWide * h);
        a.acc = b.acc + (after - 2 * here + before) / (kWide * kWide * h * h);
        a.up = Vec3(rig_->m * (a.acc + g) - a.pull).normalized();
        a.c = b.c + hooks_[k][i] + rig_->lever * (a.up - b.up);
        const Eigen::Quaterniond off = Eigen::Quaterniond::FromTwoVectors(b.up, a.up);
        a.rate = off * b.rate, a.spin_up = off * b.spin_up;
      }
    }
    if (lean_at_ >= kAll + 2 * kAhead) {
      std::swap(leaned_, leaned_next_), std::swap(rest_, rest_next_);
      leaned_from_ = lean_from_, lean_at_ = -1;
    }
  }

  /// What the mass and the wind will do over the next second, back from there to now: ten knots in each step.
  void lookAhead(long knot)
  {
    constexpr int kAhead = 120, kEach = 12;
    if (back_ < 0) {
      back_ = kAhead - 1, back_from_ = knot;
      sum_.setZero();
      more_next_.resize(kAhead);
    }
    for (int n = 0; n < kEach && back_ >= 0; ++n, --back_) {
      const long         k = back_from_ + back_;
      const ahead::Wish& r = track_.at(k);
      const auto&        l = track_.ahead(k);
      const Vec3         with = air_.wind - r.v;
      Vec3 push = (vehicle_->load_mass - air_.load_mass) * (r.acc + Vec3(0, 0, rig_->g)) + air_.drag_load * (with.norm() * with + r.v.norm() * r.v);
      if (const long m = k - leaned_from_; set_.lean && !rest_.empty()) {
        push = rest_[std::clamp(m, 0L, static_cast<long>(rest_.size()) - 1)];
      }
      const Eigen::Matrix<float, ahead::kN, 1> all = sum_ + l.felt * push.cast<float>();
      more_next_[back_].noalias() = -(l.answer * all);
      sum_.noalias() = l.closed * all;
    }
    if (back_ < 0) {
      std::swap(more_, more_next_);
      more_from_ = back_from_;
    }
  }

  /// The reference between two knots.
  void between(ahead::Wish& now, double since, long knot) const
  {
    const ahead::Wish  next = this->wish(knot + 1);
    const double       s = std::clamp(since / Track::kGrid - static_cast<double>(knot), 0.0, 1.0);
    const auto         mix = [s](Vec3& a, const Vec3& b) { a += s * (b - a); };
    mix(now.p, next.p), mix(now.v, next.v), mix(now.w, next.w), mix(now.acc, next.acc);
    now.q = now.q.slerp(s, next.q);
    for (int i = 0; i < 4; ++i) {
      auto&       a = now.a[i];
      const auto& b = next.a[i];
      mix(a.c, b.c), mix(a.v, b.v), mix(a.acc, b.acc), mix(a.up, b.up), mix(a.rate, b.rate), mix(a.spin_up, b.spin_up), mix(a.pull, b.pull);
    }
  }

  Rotors rotors(const Aircraft& own, const ahead::Command<double>& c, int i) const
  {
    const auto& x = own.state;
    Vec3        torque = x.attitude.conjugate() * Vec3(c.torque[i].x, c.torque[i].y, c.torque[i].z);
    torque += x.rate.cross(vehicle_->uav_inertia.cwiseProduct(x.rate));
    const Vec3   nose = x.attitude * Vec3::UnitX();
    const double level = std::clamp((x.attitude.toRotationMatrix()(2, 2) - 0.87) / 0.07, 0.0, 1.0);
    const double heading = -4.0 * level * std::atan2(nose.y(), nose.x()) - 4.0 * x.rate.z();
    torque.z() = std::clamp(vehicle_->uav_inertia.z() * heading, -0.1, 0.1);
    return allocate(*vehicle_, c.thrust[i] / factor_[i], torque / factor_[i]);
  }

  /// One piece of the work: a round lasts ten steps and starts from the state at its first.
  void plan(double since, long knot)
  {
    using F = Scout::F;
    constexpr int kRound = 10;
    const int     piece = static_cast<int>(k_ % kRound);
    if (air_.trust < 0.6) {  // nothing to plan with
      points_ = {}, calm_ = true, gained_ = 0, look_ = 1;
      return;
    }
    if (piece == 0) {
      const long passed = std::lround(std::floor((since - points_start_) / set_.knot + 1e-6));
      for (long n = 0; n < std::min<long>(passed, Spline::kPoints); ++n) {
        for (auto& mode : points_) {
          std::shift_left(mode.begin(), mode.end(), 1);
          mode.back() = 0;
        }
      }
      points_start_ += static_cast<double>(passed) * set_.knot;
      from_ = world_;
      round_air_ = air_;
      for (int n = 0; n < steps_; ++n) {
        ahead::Wish& w = course_wishes_[n];
        w = this->wish(knot + n);
        const double place = (since + n * Track::kGrid - points_start_) / set_.knot;
        const int    span = std::min(static_cast<int>(place + 1e-6), Spline::kPoints - 4);
        course_[n] = {&w, span, {}};
        Spline::weights(std::clamp(place - span, 0.0, 1.0), set_.knot, course_[n].weights);
      }
      best_ = 1e9f, average_ = points_;
      nothing_ = 1e9f;
    }
    if (piece > 0 && calm_) {
      return;
    }
    for (int batch = 0; batch < set_.batches; ++batch) {
      Scout::Points tries;
      // the scale of the noise differs from flight to flight: some look far, some refine
      F scale;
      for (int l = 0; l < Scout::kLanes; ++l) {
        scale[l] = static_cast<float>(set_.spread) * std::exp2(-static_cast<float>(l % 6));
      }
      const int used = std::min(Spline::kPoints, 3 + static_cast<int>(std::ceil(set_.horizon / set_.knot)) + 1);
      for (int m = 0; m < Spline::kModes; ++m) {
        for (int j = 0; j < Spline::kPoints; ++j) {
          tries[m][j] = points_[m][j];
          if (j >= 1 && j < used) {
            F noise;
            std::memcpy(&noise, &normals_[next_normal_], sizeof noise);
            next_normal_ = (next_normal_ + Scout::kLanes) & (normals_.size() - 1);
            tries[m][j] += noise * scale * (m < 3 ? 1.0f : 0.5f);
          }
        }
      }
      const bool first = piece == 0 && batch == 0;
      for (int m = 0; m < Spline::kModes; ++m) {
        for (int j = 0; j < Spline::kPoints; ++j) {
          tries[m][j][0] = first ? points_[m][j] : average_[m][j];
          if (first) {
            tries[m][j][1] = 0;
          }
        }
      }
      // with or without a look at the load is a choice too: half of the flights try the other one
      F look;
      for (int l = 0; l < Scout::kLanes; ++l) {
        look[l] = !set_.choose || l % 2 == 0 ? look_ : 1 - look_;
      }
      look[1] = first || !set_.choose ? 1.0f : look[1];
      if (first && set_.choose) {
        look[2] = 0;
        for (int m = 0; m < Spline::kModes; ++m) {
          for (int j = 0; j < Spline::kPoints; ++j) {
            tries[m][j][2] = 0;
          }
        }
      }
      const F cost = Scout::fly(*rig_, set_.tuning, round_air_, out_, from_, course_, Track::kGrid, tries, look, set_.shape);
      if (first) {
        kept_ = cost[0], nothing_ = cost[1];
        calm_ = nothing_ < static_cast<float>(set_.calm);
        if (calm_) {
          points_ = {}, gained_ = 0, look_ = 1;
          return;
        }
      }
      // the mean of the flights, the better ones counting more: a candidate of the next batch
      int   lowest = 0;
      float mean = 0;
      for (int l = 0; l < Scout::kLanes; ++l) {
        lowest = cost[l] < cost[lowest] ? l : lowest;
        mean += std::min(cost[l], 1e3f) / Scout::kLanes;
      }
      const float warmth = std::max(1e-6f, 0.15f * (mean - cost[lowest]));
      float       total = 0;
      Spline::Points sum{};
      for (int l = 0; l < Scout::kLanes; ++l) {
        const float weight = look[l] == look[lowest] ? std::exp(-(cost[l] - cost[lowest]) / warmth) : 0.0f;
        total += weight;
        for (int m = 0; m < Spline::kModes; ++m) {
          for (int j = 0; j < Spline::kPoints; ++j) {
            sum[m][j] += weight * tries[m][j][l];
          }
        }
      }
      for (auto& mode : sum) {
        for (float& p : mode) {
          p /= total;
        }
      }
      average_ = sum;
      const auto take = [&](int l) {
        for (int m = 0; m < Spline::kModes; ++m) {
          for (int j = 0; j < Spline::kPoints; ++j) {
            points_[m][j] = tries[m][j][l];
          }
        }
        best_ = cost[l], look_ = look[l];
      };
      const float enough = first ? static_cast<float>(1 - set_.margin) * std::min(kept_, 1e8f) : best_;
      if (first) {
        best_ = kept_;
      }
      if (cost[lowest] < enough) {
        take(lowest);
      }
      if (first && nothing_ < static_cast<float>(1 + set_.margin) * best_) {
        take(1);
      }
      gained_ = nothing_ - best_;
    }
  }

  SamplingSettings            set_;
  std::optional<Vehicle>      vehicle_;
  std::unique_ptr<ahead::Rig> rig_;
  ahead::Air                  air_{}, round_air_{};
  Track                       track_;
  std::array<Vec3, 4>         out_;
  double                      start_{0};
  long                        k_{0}, k_past_{0};
  bool                        seen_{false};
  Thrusts                     last_{};

  ahead::World<double>                 world_{}, from_{};
  std::array<ahead::Cable<double>, 4> cables_{};
  struct Past
  {
    double              time;
    ahead::V3<double>   p, v, w;
    ahead::Turn<double> q;
  };
  std::array<Past, 64>  past_{};
  double                idle_most_{0};
  std::array<double, 4> idle_{};             ///< s, that a cable has been long enough to pull and did not
  std::array<int, 4>    broken_{};           ///< ms, that a cable or its aircraft seems lost
  std::array<bool, 4>   lies_{};             ///< the load cells that are not listened to any more
  std::array<double, 4> off_quick_{}, off_slow_{};  ///< N, by which the cells differ from what is felt, over a short and a long time
  double                off_most_{0};
  std::array<double, 4> cell_less_{};  ///< N, the pulls as the accelerometers have them
  std::array<double, 4> factor_;
  std::array<Vec3, 4>   push_;
  Eigen::Matrix<double, 9, 1> air_x_;  ///< wind, rotor drag, inflow, and the factor of the rotors of each aircraft
  Eigen::Matrix<double, 9, 9> air_p_;
  std::optional<Vec3>         load_pushed_;  ///< N, that the load is pushed by more than is known
  Vec3                        load_pull_{Vec3::UnitZ()};
  double                      weighed_{0};   ///< s

  int                                              back_{-1};
  long                                             back_from_{0}, more_from_{0};
  Eigen::Matrix<float, ahead::kN, 1>               sum_;
  std::vector<Eigen::Matrix<float, ahead::kM, 1>> more_, more_next_;

  int                               lean_at_{-1};
  long                              lean_from_{0}, leaned_from_{0};
  std::vector<std::array<Vec3, 4>> hooks_;  ///< how far the hooks move by it
  std::vector<ahead::Wish>          leaned_, leaned_next_;
  std::vector<Eigen::Matrix<double, 5, 1>> turns_;  ///< turn, factor and 1, all times the weight
  std::vector<Vec3>                 rest_, rest_next_;  ///< N on the load that is not taken by it

  int                         steps_{0};
  std::vector<ahead::Wish>    course_wishes_;
  std::vector<Scout::Course>  course_;
  std::vector<float>          normals_;
  size_t                      next_normal_{0};
  Spline::Points              points_{}, average_{};
  double                      points_start_{-1e9};
  float                       best_{0}, kept_{0}, nothing_{0};
  double                      gained_{0};
  bool                        calm_{true};
  float                       look_{1};  ///< 1: the law looks at the load; 0: it does not, for now
};

}  // namespace slung_load::lab
