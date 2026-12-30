#pragma once

/// @file
/// Worlds of their own for the formation that shapes itself: the flight of bench.h, but the wind may rise, the load may be another than in the file, and what is
/// drawn at random may be changed while it flies. All sensors, all noise, and the joint filter as the estimator.

#include "bench.h"
#include "crystal_flight.h"

namespace slung_load::lab::crystal {

// The plant keeps its wind to itself. To let it rise in flight without touching plant.h: the address of a private member may be named in an explicit instantiation.
template<auto Member, class Tag>
struct Open
{
  friend auto open(Tag) { return Member; }
};
struct OfMean { friend auto open(OfMean); };
struct OfEffects { friend auto open(OfEffects); };
struct OfKnots { friend auto open(OfKnots); };
struct OfInputs { friend auto open(OfInputs); };
template struct Open<&Plan::x_, OfKnots>;
template struct Open<&Plan::u_, OfInputs>;
template struct Open<&Plant::wind_mean_, OfMean>;
template struct Open<&Plant::effects_, OfEffects>;

struct Event
{
  std::string name;
  double      seconds{30};
  double      load{2.0};                                          ///< kg, the truth but for the 5 % that are drawn
  std::function<void(Effects&, unsigned seed)> before{[](Effects&, unsigned) {}};
  std::function<double(double t)>              wind{[](double) { return 2.0; }};  ///< m/s, the mean
  std::function<double(double t)>              more{};                            ///< N, that the load grows heavier by
};

inline const std::vector<Event>& events()
{
  const auto side = [](unsigned seed) {
    const double a = Random(seed + 7000000).uniform(0.0, 6.283);
    return Vec3(std::cos(a), std::sin(a), 0);
  };
  const auto rise = [](double most) { return [=](double t) { return 2 + (most - 2) * std::clamp((t - 3) / 5, 0.0, 1.0); }; };
  const auto none = [](Effects&, unsigned) {};
  static const std::vector<Event> all{
    {"calm"},
    {"rise9", 30, 2.0, none, rise(9)},
    {"rise12", 30, 2.0, none, rise(12)},
    {"rise15", 30, 2.0, none, rise(15)},
    {"load1", 30, 1.0},
    {"load4", 30, 4.0},
    {"load6", 30, 6.0},
    {"load1_rise9", 30, 1.0, none, rise(9)},
    {"load4_rise9", 30, 4.0, none, rise(9)},
    {"load6_rise9", 30, 6.0, none, rise(9)},
    {"heavier20", 30, 2.0, [](Effects& e, unsigned) { e.push = Spell{4, 1e9, Vec3(0, 0, -20)}; }},
    {"swell", 100, 2.0, none, [](double) { return 2.0; }, [](double t) { return 9.81 * 5 * std::clamp(std::min((t - 5) / 40, (95 - t) / 40), 0.0, 1.0); }},
    {"heavy6", 60, 2.0, none, [](double) { return 2.0; }, [](double t) { return 9.81 * 4 * std::clamp((t - 3) / 10, 0.0, 1.0); }},
    {"light_grows", 60, 0.9, none, [](double) { return 2.0; }, [](double t) { return 9.81 * 1.1 * std::clamp((t - 20) / 30, 0.0, 1.0); }},
    {"push20", 20, 2.0, [side](Effects& e, unsigned s) { e.push = Spell{4, 4.5, 20 * side(s)}; }},
    {"push20_wind9", 20, 2.0, [side](Effects& e, unsigned s) { e.push = Spell{10, 10.5, 20 * side(s)}; }, rise(9)},
    {"lift50", 20, 2.0, [](Effects& e, unsigned) { e.push = Spell{4, 4.4, Vec3(0, 0, 50)}; }},
    {"cut", 25, 2.0, [](Effects& e, unsigned s) { e.cut = Effects::Loss{5.0, static_cast<int>(s % 4)}; }, [](double) { return 6.0; }},
  };
  return all;
}

struct Outcome
{
  bool   lost{false};
  double rms{0}, late{0}, most{0}, power{0}, apart{0}, slack{0}, tension_min{0}, known{0};
  std::array<double, 4> cone{};
  std::vector<double>   micros;
};

inline Plan hoverAt(const Vehicle& vehicle, double degrees)
{
  Plan         plan = Plan::hover(vehicle, {0, 0, 5});
  const double a = degrees * std::numbers::pi / 180;
  for (State& x : plan.*open(OfKnots{})) {
    for (int i = 0; i < 4; ++i) {
      const Eigen::Vector2d outwards = vehicle.load_hooks[i].head<2>().normalized();
      x.segment<3>(at::cable(i)) << -std::sin(a) * outwards, -std::cos(a);
      x[at::tension(i)] = vehicle.load_mass * vehicle.gravity / 4 / std::cos(a);
    }
  }
  return plan;
}

/// Thinks a flight over on the ground, between one loop and the next, for the mass and the wind that the last one taught.
class Rethink : public Shaper
{
public:
  Rethink() : Shaper(How::keep) {}
  double ms{0}, before{0}, after{0};

  /// The same way of the load with another formation. The plan's own mass stays the measure of its pulls if `scaled` is false.
  Plan plan(const Vehicle& vehicle, const Plan& old, double mass, const Vec3& wind, bool change, bool scaled)
  {
    this->begin(vehicle, old, 0);
    mass_ = mass, wind_ = wind_slow_ = wind;
    const auto begun = std::chrono::steady_clock::now();
    Chain      chain = this->chainNow();
    chain.held = 3;  // it begins as the formation stands on the ground of the last loop, or the estimator, which begins with a cone, is lost
    if (change) {
      chain.solve(40);
    }
    ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begun).count(), before = chain.before, after = chain.after;
    Plan         made = old;
    auto&        x = made.*open(OfKnots{});
    auto&        u = made.*open(OfInputs{});
    const double size = mass / vehicle.load_mass;
    const auto   pulls = [&](long k) {  // on the load, world, in still air
      const State              s = old.state(0.05 * static_cast<double>(k));
      const Eigen::Quaterniond back = attitude(s).conjugate();
      Pulls                    f = size * (back.toRotationMatrix() * this->base(s));
      f.reshaped() += crystal_->null() * chain.changeAt(static_cast<double>(k));
      return Pulls(attitude(s).toRotationMatrix() * f);
    };
    const long n = static_cast<long>(x.size());
    for (long k = 0; change && k < n; ++k) {
      const Pulls a = pulls(k - 1), b = pulls(k), c = pulls(k + 1);
      for (int i = 0; i < 4; ++i) {
        // the plan's own turning is known exactly: only the change of it is taken by differences
        const State q = old.state(0.05 * static_cast<double>(k));
        const auto  was = [&](long j) { return part(old.state(0.05 * static_cast<double>(j)), at::cable(i)); };
        const Vec3  s = -b.col(i).normalized(), s0 = -a.col(i).normalized() - was(k - 1), s1 = -c.col(i).normalized() - was(k + 1), here = s - was(k);
        const Vec3  r = part(q, at::cable_rate(i)), old_dot = r.cross(was(k)), old_ddot = part(q, at::cable_acceleration(i)).cross(was(k)) + r.cross(old_dot);
        const Vec3  dot = old_dot + (s1 - s0) / 0.1, ddot = old_ddot + (s1 - 2 * here + s0) / 0.0025;
        x[k].segment<3>(at::cable(i)) = s;
        x[k].segment<3>(at::cable_rate(i)) = s.cross(dot);
        x[k].segment<3>(at::cable_acceleration(i)) = s.cross(ddot);
        x[k][at::tension(i)] = b.col(i).norm();
      }
    }
    for (long k = 0; !change && k < n; ++k) {
      for (int i = 0; i < 4; ++i) {
        x[k][at::tension(i)] *= size;
      }
    }
    if (!scaled) {
      for (auto& s : x) {
        for (int i = 0; i < 4; ++i) {
          s[at::tension(i)] /= size;
        }
      }
    }
    for (long k = 0; k + 1 < n; ++k) {
      for (int i = 0; i < 4; ++i) {
        u[k].segment<3>(4 * i) = (x[k + 1] - x[k]).segment<3>(at::cable_acceleration(i)) / 0.05;
        u[k][4 * i + 3] = (x[k + 1] - x[k])[at::tension(i)] / 0.05;
      }
    }
    return made;
  }
};

using Peek = std::function<void(double, const Plant&, const Sight&)>;

inline Outcome flyEvent(Law& law, const Vehicle& vehicle, const Plan& plan, const Event& event, unsigned seed, bool harsh = false, const Peek& peek = {})
{
  constexpr double kDt = Plant::kStep, kHold = 3.0, kWire = 0.005;
  Effects          effects = everyEffect(seed);
  if (harsh) {
    test::Conditions c{.effects = effects};
    std::ranges::find(scenarios(), "real_hover", &Scenario::name)->happens(c);
    effects = c.effects;
  }
  effects.wind_mean = event.wind(0);
  event.before(effects, seed);
  Vehicle truth = vehicle;
  truth.load_mass = event.load, truth.load_inertia *= event.load / vehicle.load_mass;
  Plant plant(truth, MODEL_FILE, effects);
  State begin = plan.state(0);
  for (int i = 0; i < 4; ++i) {
    begin[at::tension(i)] *= event.load / vehicle.load_mass;
  }
  plant.reset(begin);
  JointOnboard      onboard(plant, vehicle, effects);
  Sight             sight{};
  std::deque<Sight> wire;
  const auto        look = [&](double now) {
    onboard.step(now);
    sight.time = now;
    for (int i = 0; i < 4; ++i) {
      if (const auto state = onboard.uavs[i].state()) {
        sight.own[i] = {*state, onboard.tensions[i], onboard.felt[i]};
      }
    }
    if (const auto formation = onboard.joint.formation()) {
      sight.formation = *formation, sight.formation_time = onboard.joint.time(), sight.outside = onboard.joint.outside(), sight.learnt = onboard.joint.learnt();
    }
    wire.push_back(sight);
    while (wire.size() > 1 && wire[1].time <= now - kWire + 1e-9) {
      wire.pop_front();
    }
    Sight        given = sight;
    const Sight& old = wire.front();
    given.heard = old.own, given.formation = old.formation, given.formation_time = old.formation_time, given.outside = old.outside, given.learnt = old.learnt;
    return given;
  };
  law.begin(vehicle, plan, 0.0);
  for (long k = std::lround(kHold / kDt); k > 0; --k) {
    const Sight given = look(-static_cast<double>(k) * kDt);
    if (k <= 300) {
      law.step(given);
    }
  }
  Outcome    r;
  const auto mean = open(OfMean{});
  const auto what = open(OfEffects{});
  const Vec3 from = (plant.*mean).normalized();
  const long steps = std::lround(event.seconds / kDt), first = std::lround(3 / kDt), late = steps - std::lround(10 / kDt);
  double     squares = 0, late_squares = 0, unknown = 0;
  r.apart = 1e9, r.tension_min = 1e9;
  for (long k = 0; k < steps; ++k) {
    const double now = static_cast<double>(k) * kDt, blows = event.wind(now);
    plant.*mean = blows * from;
    (plant.*what).wind_turbulence = 0.5 + 0.12 * std::max(0.0, blows - 2);  // gusts grow with the wind
    if (event.more) {
      (plant.*what).push = Spell{0, 1e9, Vec3(0, 0, -event.more(now))};
    }
    const Sight given = look(now);
    const auto  begun = std::chrono::steady_clock::now();
    Thrusts     thrusts = law.step(given);
    r.micros.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - begun).count());
    for (auto& each : thrusts) {
      for (double& t : each) {
        if (!std::isfinite(t)) {
          r.lost = true, t = 0;
        }
        t = std::clamp(t, 0.0, vehicle.rotor_max);
        r.power += std::pow(t, 1.5);
      }
    }
    const State  x = plant.formation();
    const double error = (x.head<3>() - Vec3(0, 0, 5)).norm();
    squares += k >= first ? error * error : 0, late_squares += k >= late ? error * error : 0;
    unknown += (part(given.formation, at::position) - x.head<3>()).squaredNorm();
    r.most = std::max(r.most, k >= first ? error : 0);
    for (int i = 0; i < 4; ++i) {
      const bool gone = effects.cut && effects.cut->aircraft == i && now >= effects.cut->from;
      if (!gone) {
        r.tension_min = std::min(r.tension_min, x[at::tension(i)]);
        r.slack += x[at::tension(i)] <= 0 ? kDt : 0;
      }
      for (int j = i + 1; j < 4; ++j) {
        r.apart = std::min(r.apart, (plant.uav(i).position - plant.uav(j).position).norm());
      }
    }
    if (peek) {
      peek(now, plant, given);
    }
    plant.step(thrusts);
    if (!x.allFinite() || error > 6 || r.lost) {
      r.lost = true;
      break;
    }
  }
  const double hover = 16 * std::pow((4 * vehicle.uav_mass + event.load) * vehicle.gravity / 16, 1.5);
  r.power /= static_cast<double>(steps) * hover;
  r.rms = std::sqrt(squares / static_cast<double>(steps - first)), r.late = std::sqrt(late_squares / static_cast<double>(steps - late));
  r.known = std::sqrt(unknown / static_cast<double>(steps));
  const State end = plant.formation();
  for (int i = 0; i < 4; ++i) {
    r.cone[i] = std::acos(std::clamp(-end[at::cable(i) + 2], -1.0, 1.0)) * 180 / std::numbers::pi;
  }
  r.lost = r.lost || r.apart < vehicle.span();
  return r;
}

}  // namespace slung_load::lab::crystal
