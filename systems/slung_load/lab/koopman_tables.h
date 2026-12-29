#pragma once

/// @file
/// All that the Koopman law computes before a flight: along the plan, the slopes of the lifted model, the gains of the controller and those of
/// the observer. Constants that no file knows (wind, masses, lengths) are carried as states that stay as they are; any function of them does too,
/// so the drag, which is not linear in the wind, becomes linear in a few functions of it.

#include "koopman_model.h"

#include <Eigen/Cholesky>

#include <cstdlib>
#include <fstream>
#include <map>
#include <memory>
#include <string>
#include <unistd.h>

namespace slung_load::lab::koopman {

inline constexpr const char* kMade = __TIMESTAMP__;  ///< of the code that makes the gains


/// A value to tune, from the environment.
inline double knob(const char* name, double normal)
{
  const char* text = std::getenv(name);
  return text ? std::atof(text) : normal;
}

inline constexpr int kLift = 12, kP = 13 + kLift + 15;  ///< of the constants: one, mass, factors, lengths, push, functions of the wind, air of the rotors, others, jets
using MatX = Eigen::Matrix<double, kX, kX>;
using MatU = Eigen::Matrix<double, kX, kU>;
using MatP = Eigen::Matrix<double, kX, kP>;
using Gain = Eigen::Matrix<double, kU, kX>;
using GainP = Eigen::Matrix<double, kU, kP>;
using Lift = Eigen::Matrix<double, kLift, 1>;
using Constants = Eigen::Matrix<double, kP, 1>;

inline Lift lift(const Vec3& wind)
{
  const Vec3 w = wind / 5.0;
  Lift       f;
  f << w, w.norm() * w, w.x() * w.x(), w.y() * w.y(), w.z() * w.z(), w.x() * w.y(), w.x() * w.z(), w.y() * w.z();
  return f;
}

struct Weights
{
  double place = knob("K_PLACE", 2000), speed = knob("K_SPEED", 20), turn = knob("K_TURN", 20), spin = knob("K_SPIN", 0.5);
  double uav = knob("K_UAV", 6), uav_speed = knob("K_UAV_SPEED", 0.5), tilt = knob("K_TILT", 2), tilt_rate = knob("K_TILT_RATE", 0.02);
  double tension = knob("K_TENSION", 0.05), torque = knob("K_TORQUE", 1), thrust = knob("K_THRUST", 0.02);
  /// Without the load's estimator the place of the load is a guess: then the aircraft keep to their own places, and the load hangs between them.
  static Weights soft()
  {
    Weights w;
    w.place = knob("K_SOFT_PLACE", 300), w.speed = knob("K_SOFT_SPEED", 20), w.turn = knob("K_SOFT_TURN", 20);
    w.uav = knob("K_SOFT_UAV", 100), w.uav_speed = knob("K_SOFT_UAV_SPEED", 20), w.tension = knob("K_SOFT_TENSION", 0.02);
    return w;
  }
  double real_torque = knob("K_REAL_TORQUE", 0.2), real_thrust = knob("K_REAL_THRUST", 0.005);
};

/// The tensions that lie ahead, for one start: free = ahead + by_error * error + by_constant * constants, and what corrections of the commands
/// do to them. The corrections are held over blocks of time; the gain stays in charge, so they cost their own size alone.
struct Horizon
{
  static constexpr int                kTimes = 10, kRows = 4 * kTimes, kBlocks = 5;
  static constexpr std::array<int, 10> kAt{9, 12, 15, 21, 27, 36, 48, 63, 81, 105};  ///< steps of 4 ms from the start
  static constexpr std::array<int, 6>  kEdge{0, 6, 15, 30, 60, 105};
  Eigen::Matrix<float, kRows, kX>      by_error;
  Eigen::Matrix<float, kRows, kP>      by_constant;
  Eigen::Matrix<float, kRows, 1>       ahead;
  Eigen::Matrix<float, kRows, kRows>   by_price;  ///< what a price on each tension does to all of them
  Eigen::Matrix<float, kU, kRows>      first;     ///< and to the commands now
};

struct Tables
{
  static constexpr double kDt = 0.004;
  static constexpr int    kKeep = 3;  ///< every so many steps a gain is kept

  Model                                                        model;
  double                                                       begin{-0.504}, end{0};
  std::vector<Nominal>                                         nominal;  ///< every kDt
  std::vector<Eigen::Matrix<float, kU, kX>>                    k;        ///< every kKeep * kDt
  std::vector<Eigen::Matrix<float, kU, kP>>                    kp;
  std::vector<Horizon>                                         horizons;  ///< at the times of k

  struct Slopes
  {
    MatX a;
    MatU b;
    MatP e;
    Eigen::Matrix<double, 4, kX> tension;
  };

  Slopes slopes(const Nominal& now, const Nominal& next, const Vec3& known) const
  {
    constexpr int    sub = 4;
    constexpr double h = 1e-4;
    Slopes           s;
    Unknown          still;
    still.mass = model.c.load_mass;
    const auto on = [&](const Formation& x, const Command& u, const Unknown& o) {
      Formation y = x;
      for (int k = 0; k < sub; ++k) {
        model.step(y, u, o, kDt / sub);
      }
      return apart(y, next.x);
    };
    const auto pulls = [&](const Formation& x) {
      Eigen::Vector4d t;
      Vec3            a, b;
      for (int i = 0; i < 4; ++i) {
        t[i] = model.tension(x, still, i, a, b);
      }
      return t;
    };
    for (int j = 0; j < kX; ++j) {
      const Formation up = moved(now.x, h * Error::Unit(j)), down = moved(now.x, -h * Error::Unit(j));
      s.a.col(j) = (on(up, now.u, still) - on(down, now.u, still)) / (2 * h);
      s.tension.col(j) = (pulls(up) - pulls(down)) / (2 * h);
    }
    for (int j = 0; j < kU; ++j) {
      Command up = now.u, down = now.u;
      (j % 4 == 3 ? up.f[j / 4] : up.m[j / 4][j % 4]) += h;
      (j % 4 == 3 ? down.f[j / 4] : down.m[j / 4][j % 4]) -= h;
      s.b.col(j) = (on(now.x, up, still) - on(now.x, down, still)) / (2 * h);
    }
    s.e.col(0) = on(now.x, now.u, still);
    for (int j = 1; j < 13; ++j) {
      Unknown    up = still, down = still;
      const auto change = [&](Unknown& o, double d) {
        (j == 1 ? o.mass : j < 6 ? o.factor[j - 2] : j < 10 ? o.longer[j - 6] : o.push[j - 10]) += d;
      };
      change(up, h), change(down, -h);
      s.e.col(j) = (on(now.x, now.u, up) - on(now.x, now.u, down)) / (2 * h);
    }
    s.e.rightCols<kP - 13>().setZero();
    for (int j = 0; j < 2; ++j) {
      Unknown up = still, down = still;
      (j == 0 ? up.flap : up.inflow) = 0.01, (j == 0 ? down.flap : down.inflow) = -0.01;
      s.e.col(25 + j) = (on(now.x, now.u, up) - on(now.x, now.u, down)) / 0.02;
    }
    for (int i = 0; i < 4; ++i) {
      s.e.block<3, 3>(of(i), 27 + 3 * i).diagonal().setConstant(kDt * kDt / 2 / model.c.uav_mass);
      s.e.block<3, 3>(of(i, 3), 27 + 3 * i).diagonal().setConstant(kDt / model.c.uav_mass);
    }
    s.e.block<3, 1>(0, 39) = kDt * kDt / 2 / model.c.load_mass * known, s.e.block<3, 1>(3, 39) = kDt / model.c.load_mass * known;
    const auto air = [&](const Vec3& v, double area, double mass, int row) {
      Eigen::Matrix<double, 3, Eigen::Dynamic> f(3, winds_.size());
      for (size_t n = 0; n < winds_.size(); ++n) {
        f.col(n) = model.c.drag(area, v, winds_[n]) - model.c.drag(area, v, Vec3::Zero());
      }
      const Eigen::Matrix<double, 3, kLift> slope = f * unlift_ / mass;
      s.e.block<3, kLift>(row + 3, 13) = kDt * slope;
      s.e.block<3, kLift>(row, 13) = kDt * kDt / 2 * slope;
    };
    air(now.x.v, model.c.load_area, model.c.load_mass, 0);
    for (int i = 0; i < 4; ++i) {
      air(now.x.uav[i].v, model.c.uav_area, model.c.uav_mass, of(i));
    }
    return s;
  }

  /// @p cache: a file for the gains, which take some seconds to compute; made when it is not there.
  Tables(const Vehicle& vehicle, const Plan& plan, double stiffness, const Weights& weights, const Profile& profile, const std::string& cache) : model{vehicle, stiffness}, end(plan.duration() + 0.5)
  {
    const bool ahead = knob("Q_TAUT", 0) > 0;
    Random random(7);
    Eigen::Matrix<double, Eigen::Dynamic, kLift> features(300, kLift);
    for (int n = 0; n < 300; ++n) {
      winds_.push_back(knob("K_LIFT_WIND", 5) * random.normal3());
      winds_.back().z() *= 0.3;
      features.row(n) = lift(winds_[n]).transpose();
      if (knob("K_LIFT", 1) == 0) {
        features.row(n).tail<kLift - 3>().setZero();  // for comparison: the drag as linear in the wind
      }
    }
    unlift_ = features * (features.transpose() * features + 1e-6 * Eigen::Matrix<double, kLift, kLift>::Identity()).inverse();

    const Path path(model, plan);
    const int  steps = static_cast<int>(std::ceil((end - begin) / kDt / kKeep)) * kKeep;
    for (int n = 0; n <= steps + 1; ++n) {
      nominal.push_back(path.at(begin + n * kDt));
    }
    if (!ahead && this->load(cache, steps / kKeep + 1)) {
      return;
    }
    std::vector<Slopes> all(steps + 1);
    for (int n = 0; n <= steps; ++n) {
      all[n] = slopes(nominal[n], nominal[n + 1], profile.at(begin + n * kDt));
    }
    gains(all, weights, ahead);
    if (!ahead) {
      this->save(cache);
    }
  }

  template<class M>
  static M between(const std::vector<M>& table, double place)
  {
    place = std::clamp(place, 0.0, static_cast<double>(table.size() - 1) - 1e-9);
    const auto  n = static_cast<size_t>(place);
    const float s = static_cast<float>(place - static_cast<double>(n));
    return (1 - s) * table[n] + s * table[n + 1];
  }
  double row(double t) const
  {
    return (t - begin) / (kDt * kKeep);
  }
  Nominal at(double t) const
  {
    const double place = std::clamp((t - begin) / kDt, 0.0, static_cast<double>(nominal.size() - 1) - 1e-9);
    const auto   n = static_cast<size_t>(place);
    const double s = place - static_cast<double>(n);
    const Nominal &a = nominal[n], &b = nominal[n + 1];
    Nominal        r{moved(a.x, s * apart(b.x, a.x)), a.u};
    for (int i = 0; i < 4; ++i) {
      r.u.m[i] += s * (b.u.m[i] - a.u.m[i]), r.u.f[i] += s * (b.u.f[i] - a.u.f[i]);
    }
    return r;
  }

private:
  bool load(const std::string& file, int rows)
  {
    std::ifstream in(file, std::ios::binary);
    k.resize(rows), kp.resize(rows);
    for (int n = 0; in && n < rows; ++n) {
      in.read(reinterpret_cast<char*>(k[n].data()), sizeof(float) * k[n].size());
      in.read(reinterpret_cast<char*>(kp[n].data()), sizeof(float) * kp[n].size());
    }
    return static_cast<bool>(in) && in.peek() == std::ifstream::traits_type::eof();
  }
  void save(const std::string& file) const
  {
    const std::string mine = file + "." + std::to_string(::getpid());  // others may be at it too
    {
      std::ofstream out(mine, std::ios::binary);
      for (size_t n = 0; n < k.size(); ++n) {
        out.write(reinterpret_cast<const char*>(k[n].data()), sizeof(float) * k[n].size());
        out.write(reinterpret_cast<const char*>(kp[n].data()), sizeof(float) * kp[n].size());
      }
    }
    std::rename(mine.c_str(), file.c_str());
  }

  void gains(const std::vector<Slopes>& all, const Weights& w, bool ahead)
  {
    Error         q;
    q.segment<3>(0).setConstant(w.place), q.segment<3>(3).setConstant(w.speed), q.segment<3>(6).setConstant(w.turn), q.segment<3>(9).setConstant(w.spin);
    for (int i = 0; i < 4; ++i) {
      q.segment<3>(of(i, 0)).setConstant(w.uav), q.segment<3>(of(i, 3)).setConstant(w.uav_speed), q.segment<3>(of(i, 6)).setConstant(w.tilt);
      q.segment<3>(of(i, 9)).setConstant(w.tilt_rate), q.segment<3>(of(i, 12)).setConstant(w.real_torque), q[of(i, 15)] = w.real_thrust;
    }
    Eigen::Matrix<double, kU, 1> r;
    for (int j = 0; j < kU; ++j) {
      r[j] = j % 4 == 3 ? w.thrust : w.torque;
    }
    MatX p = 10 * MatX(q.asDiagonal());
    MatP pp = MatP::Zero();
    // what is constant stays, a push and what else pushes an aircraft die away
    Constants lasts = Constants::Ones();
    lasts.segment<3>(10).setConstant(std::exp(-kDt / knob("K_PUSH_TIME", 1e3))), lasts.segment<12>(27).setConstant(std::exp(-kDt / knob("K_OTHER_TIME", 1.0)));
    Gain  gain;
    Eigen::Matrix<double, kU, kU> weight;
    GainP gain_p;
    const auto back = [&](const Slopes& s) {
      const MatU                        pb = p.selfadjointView<Eigen::Lower>() * s.b;
      Eigen::Matrix<double, kU, kU>     h = s.b.transpose() * pb;
      h.diagonal() += kDt * r;
      weight = h;
      const Eigen::LLT<Eigen::Matrix<double, kU, kU>> llt(h);
      gain = llt.solve(pb.transpose() * s.a);
      const MatP carried = p.selfadjointView<Eigen::Lower>() * s.e + pp * lasts.asDiagonal();
      gain_p = llt.solve(s.b.transpose() * carried);
      const MatX closed = s.a - s.b * gain;
      pp = closed.transpose() * carried;
      for (int i = 0; i < 4; ++i) {  // a longer cable is a slacker one
        pp.col(6 + i) -= kDt * w.tension * model.stiffness * s.tension.row(i).transpose();
      }
      const MatX pa = p.selfadjointView<Eigen::Lower>() * closed;
      p.noalias() = s.a.transpose() * pa;
      p.diagonal() += kDt * q;
      p.noalias() += kDt * w.tension * s.tension.transpose() * s.tension;
      p = 0.5 * (p + p.transpose()).eval();
    };
    for (int n = 0; n < 2500; ++n) {
      back(all.back());
    }
    const int steps = static_cast<int>(all.size()) - 1;
    const int beyond = steps + Horizon::kAt.back() + 1;
    std::vector<MatX>                          closed(beyond);
    std::vector<MatP>                          drift(beyond);
    std::vector<Eigen::Matrix<double, kU, kU>> price(beyond);
    const auto keep = [&](const Slopes& s, int n) {
      closed[n] = s.a - s.b * gain, drift[n] = s.e - s.b * gain_p, price[n] = weight;
    };
    for (int n = beyond - 1; n > steps; --n) {
      keep(all.back(), n);
    }
    k.resize(steps / kKeep + 1), kp.resize(steps / kKeep + 1);
    for (int n = steps; n >= 0; --n) {
      back(all[n]);
      keep(all[n], n);
      if (n % kKeep == 0) {
        k[n / kKeep] = gain.cast<float>(), kp[n / kKeep] = gain_p.cast<float>();
      }
    }
    if (ahead) {
      lookAhead(all, closed, drift, price, lasts);
    }
  }

  /// Backwards from each tension that lies ahead: what the error, the constants and the commands before it do to it.
  void lookAhead(const std::vector<Slopes>& all, const std::vector<MatX>& closed, const std::vector<MatP>& drift,
                 const std::vector<Eigen::Matrix<double, kU, kU>>& price, const Constants& lasts)
  {
    constexpr int                 far = Horizon::kAt.back();
    const int                     last = static_cast<int>(all.size()) - 1;
    using Commands = Eigen::Matrix<double, 4, kU>;
    std::vector<std::array<std::array<Commands, Horizon::kBlocks>, Horizon::kTimes>> to(k.size());
    horizons.resize(k.size());
    for (int at = 0; at <= last + far; ++at) {
      const Slopes&                here = all[std::min(at, last)];
      Eigen::Matrix<double, 4, kX> y = here.tension;
      Eigen::Matrix<double, 4, kP> z = Eigen::Matrix<double, 4, kP>::Zero();
      std::vector<Commands>        sum(far + 1, Commands::Zero());  // of all commands from `steps back` on
      Eigen::Vector4d              planned;
      Vec3                         s, lever;
      Unknown                      still;
      still.mass = model.c.load_mass;
      for (int i = 0; i < 4; ++i) {
        z(i, 6 + i) = -model.stiffness;
        planned[i] = model.tension(nominal[std::min(at, last)].x, still, i, s, lever);
      }
      for (int n = 0; n <= far && at - n >= 0; ++n) {
        if (n > 0) {
          const int m = at - n;
          z = (z * lasts.asDiagonal() + y * drift[m]).eval();
          sum[n] = sum[n - 1] + y * all[std::min(m, last)].b;
          y = (y * closed[m]).eval();
        }
        const auto j = std::ranges::find(Horizon::kAt, n) - Horizon::kAt.begin();
        const int  start = at - n;
        if (j == Horizon::kTimes || start % kKeep != 0 || start / kKeep >= static_cast<int>(k.size())) {
          continue;
        }
        Horizon& h = horizons[start / kKeep];
        h.by_error.middleRows<4>(4 * j) = y.cast<float>(), h.by_constant.middleRows<4>(4 * j) = z.cast<float>();
        h.ahead.segment<4>(4 * j) = planned.cast<float>();
        for (int b = 0; b < Horizon::kBlocks; ++b) {
          const int from = std::max(0, n - Horizon::kEdge[b]), until = std::max(0, n - Horizon::kEdge[b + 1]);
          to[start / kKeep][j][b] = sum[from] - sum[until];
        }
      }
    }
    for (size_t row = 0; row < k.size(); ++row) {
      Eigen::Matrix<double, Horizon::kRows, Horizon::kRows> all_prices = Eigen::Matrix<double, Horizon::kRows, Horizon::kRows>::Zero();
      for (int b = 0; b < Horizon::kBlocks; ++b) {
        Eigen::Matrix<double, kU, kU> w = Eigen::Matrix<double, kU, kU>::Zero();
        for (int n = Horizon::kEdge[b]; n < Horizon::kEdge[b + 1]; ++n) {
          w += price[static_cast<int>(row) * kKeep + n];
        }
        Eigen::Matrix<double, Horizon::kRows, kU> g;
        for (int j = 0; j < Horizon::kTimes; ++j) {
          g.middleRows<4>(4 * j) = to[row][j][b];
        }
        const Eigen::Matrix<double, kU, Horizon::kRows> back = w.llt().solve(g.transpose());
        all_prices += g * back;
        if (b == 0) {
          horizons[row].first = back.cast<float>();
        }
      }
      horizons[row].by_price = all_prices.cast<float>();
    }
  }

  std::vector<Vec3>                            winds_;
  Eigen::Matrix<double, Eigen::Dynamic, kLift> unlift_;
};

}  // namespace slung_load::lab::koopman
