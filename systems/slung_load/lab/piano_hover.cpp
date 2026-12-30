// A grand piano at rest and on its way from flat to its side, in MuJoCo, in the wind that the aircraft make themselves.
//   piano_hover CASE DRAFT FACE_LAW KNOWN GAIN FIRST_SEED LAST_SEED
// CASE: flat (hall), spread, compact (on its side, corridor of 1.3 m), roll (hall, flat to its side and back in 15 s each).
// KNOWN: truth (its forces 0.3 s late), or joint (JointFilter on all sensors, in the harsh world). GAIN: sharp, mixed (as the law likes), gentle.
#include "joint_onboard.h"

#include "slung_load/holding.h"
#include "slung_load/hover_gain.h"
#include "slung_load/whole_law.h"

#include <cstdio>
#include <cstring>
#include <iostream>
#include <string>

using namespace slung_load;
using namespace slung_load::whole;

namespace {

constexpr double kPassage = 1.3, kRollTime = 15.0, kRest = 5.0, kHover = 60.0;
constexpr double kTurbulence = 0.25;  // of the jets
constexpr double kFor = 0.5;  // m/s, the draft that a formation is chosen for

struct Case
{
  std::vector<HoverTable::Stop> stops;
  double                        width{0}, duration{kHover};
  Sway                          expected{};
};

RestingAir jets(const Vehicle& vehicle, const std::string& law)
{
  const auto room = std::make_shared<RoomAir>(vehicle, RoomAirConfig{.load_size = vehicle.load_size, .face_law = law});
  return [room](const World& x) {
    const auto moving = [](const Body& b) { return Moving{b.p, b.v, b.q, b.w}; };
    AirScene   scene;
    scene.load = moving(x.load);
    for (int i = 0; i < 4; ++i) {
      scene.uav[i] = moving(x.uav[i]), scene.thrust[i] = x.push[i].thrust;
    }
    return room->onLoad(scene);
  };
}

Sway swayOf(const Vehicle& vehicle, const Hold& hold, double draft, const std::string& law, const Weights& weights)
{
  const Harsh     harsh = harshWorld();
  const HoverGain gain = hoverGain(slopes(Model(vehicle), hold.knot, {.force = hold.air.force}), weights);
  return expectedSway(vehicle, hold, gain.x, gain.d, {.load_size = vehicle.load_size, .face_law = law, .draft = draft}, harsh.rotor_drag, harsh.inflow);
}

/// m, that is left between the walls when all stray by four deviations; without walls as if they were a metre away.
double toSpare(const Vehicle& vehicle, const Hold& hold, const Sway& sway, double width)
{
  double least = (width > 0 ? width / 2 : 1.0) - vehicle.load_size.z() / 2 - 4 * sway.corner;
  for (int i = 0; i < 4; ++i) {
    const double off = width > 0 ? std::abs(hold.knot.x.uav[i].p.y()) : 0.0;
    least = std::min(least, (width > 0 ? width / 2 : 1.0) - vehicle.span() / 2 - off - 4 * sway.aircraft[i]);
  }
  return least;
}

Case prepare(const Vehicle& vehicle, const std::string& name, double draft, const std::string& law, const Weights& weights)
{
  const auto attitude = [](double deg) { return Eigen::Quaterniond(Eigen::AngleAxisd(deg * std::numbers::pi / 180, Vec3::UnitX())); };
  HoldAsk    ask{.attitude = attitude(name == "flat" ? 0 : 90), .position = Vec3(0, 0, 3), .load_size = vehicle.load_size, .air = jets(vehicle, law)};
  Case       made;
  if (name == "spread" || name == "compact") {
    ask.width = made.width = kPassage;
    ask.reach = name == "compact" ? 1.5 + vehicle.span() / 2 : 0.0;
  }
  std::vector<Hold> all;
  for (const double margin : {0.0, 0.05, 0.10, 0.15, 0.20}) {  // m, that they keep from the walls
    ask.width = made.width > 0 ? made.width - 2 * margin : 0.0;
    std::ranges::move(holds(vehicle, ask, made.width > 0 ? 40 : 60, 1), std::back_inserter(all));
    if (made.width == 0) {
      break;
    }
  }
  std::vector<std::pair<double, size_t>> order;
  for (size_t k = 0; k < all.size(); ++k) {
    try {
      order.emplace_back(-toSpare(vehicle, all[k], swayOf(vehicle, all[k], kFor, law, weights), made.width), k);
    } catch (const std::runtime_error&) {
    }
  }
  std::ranges::sort(order);
  const auto stop = [](double time, const Hold& hold) { return HoverTable::Stop{time, hold.knot, {.force = hold.air.force}}; };
  if (order.empty()) {
    throw std::runtime_error("nothing holds it: " + name);
  }
  if (name != "roll") {
    const Hold& best = all[order[0].second];
    made.stops = {stop(0, best)};
    made.expected = swayOf(vehicle, best, draft, law, weights);
    return made;
  }
  // from its side down to flat, a little at a time; the first of the best that gets there without a jump
  constexpr double kDegrees = 2.0, kJump = 0.1 * kDegrees;  // m of an aircraft
  for (const auto& [_, k] : order) {
    std::vector<Hold> way{all[k]};
    for (double deg = 90 - kDegrees; deg > -1e-9; deg -= kDegrees) {
      ask.attitude = attitude(deg);
      const auto next = holdNear(vehicle, ask, way.back().pulls);
      double     jump = 0;
      for (int i = 0; next && i < 4; ++i) {
        jump = std::max(jump, (next->knot.x.uav[i].p - way.back().knot.x.uav[i].p).norm());
      }
      if (!next || jump > kJump) {
        break;
      }
      way.push_back(*next);
    }
    if (static_cast<double>(way.size()) < 90 / kDegrees + 1) {
      continue;
    }
    std::ranges::reverse(way);  // flat first
    const auto count = static_cast<double>(way.size() - 1);
    const auto when = [&](double part) { return std::acos(1 - 2 * part) / std::numbers::pi * kRollTime; };  // slow at both ends
    for (size_t n = 0; n < way.size(); ++n) {
      made.stops.push_back(stop(kRest + when(static_cast<double>(n) / count), way[n]));
    }
    for (size_t n = 1; n < way.size(); ++n) {
      made.stops.push_back(stop(2 * kRest + kRollTime + when(static_cast<double>(n) / count), way[way.size() - 1 - n]));
    }
    made.stops.insert(made.stops.begin() + static_cast<long>(way.size()), stop(2 * kRest + kRollTime, way.back()));
    made.duration = 3 * kRest + 2 * kRollTime;
    return made;
  }
  throw std::runtime_error("no way from its side to flat without a jump");
}

/// As Plant::reset wants it.
State stateOf(const Vehicle& vehicle, const Knot& knot)
{
  State       x = State::Zero();
  const Model model(vehicle);
  const Body& load = knot.x.load;
  x.segment<3>(at::position) = load.p;
  x.segment<4>(at::attitude) << load.q.w(), load.q.vec();
  for (int i = 0; i < 4; ++i) {
    const Pull line = model.pull(load, knot.x.uav[i], i, {});
    x.segment<3>(at::cable(i)) = line.direction, x[at::tension(i)] = line.tension;
  }
  return x;
}

/// What a filter would say that knew all but the forces, which it hears 0.3 s late.
class Truth
{
public:
  explicit Truth(const Vehicle& vehicle) : v_(vehicle) {}
  Seen look(const Plant& plant, double now)
  {
    Seen seen{now, now, plant.formation(), v_.still(), {}, {}, {}};
    const auto   late = [](Vec3& known, const Vec3& force) { known += Plant::kStep / 0.3 * (force - known); };
    const State& x = seen.formation;
    Vec3         on_load = v_.load_mass * (attitude(x) * plant.specificForce(0));
    for (int i = 0; i < 4; ++i) {
      const UavState u = plant.uav(i);
      const Vec3     pull = plant.tension(i) * part(x, at::cable(i));
      double         thrust = 0;
      for (const double speed : plant.rotorSpeeds(i)) {
        thrust += v_.thrustOf(speed);
      }
      on_load += pull;
      late(uav_[i], v_.uav_mass * (u.attitude * plant.specificForce(i + 1)) - pull - thrust * (u.attitude * Vec3::UnitZ()));
      seen.learnt.uavs[i] = u, seen.learnt.uav_push[i] = uav_[i];
      seen.learnt.tension[i] = plant.tension(i), seen.learnt.length[i] = v_.cable_length, seen.learnt.strength[i] = 1;
      seen.heard[i] = {u.attitude, u.rate, plant.rotorSpeeds(i)};
    }
    late(load_, on_load);
    seen.learnt.push = load_, seen.learnt.give = 1 / v_.cable_stiffness;
    return seen;
  }
  void know(const Vec3& push) { load_ = push; }

private:
  Vehicle             v_;
  Vec3                load_{Vec3::Zero()};
  std::array<Vec3, 4> uav_{Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};
};

struct Flight
{
  const char* lost{""};
  double      corner{0}, corner_z{0}, uav{0};       ///< m, RMS
  double      corner_most{0}, uav_most{0};          ///< m
  double      tension{1e9}, clear{1e9}, thrust{0};  ///< N, m, N
  double      until{0};
};

Flight fly(const Vehicle& vehicle, const Case& what, const std::shared_ptr<const HoverTable>& table, double draft, const std::string& law, bool joint, unsigned seed,
           std::ostream* film)
{
  Effects effects{.rotor_lag = true, .noise = joint, .mismatch = joint, .seed = seed, .harsh = harshWorld()};
  if (!joint) {
    effects.harsh.stiffer = 1, effects.harsh.substeps = 1, effects.harsh.fix_wander = 0;
  }
  Plant plant(vehicle, MODEL_FILE, effects,
              std::make_unique<RoomAir>(vehicle, RoomAirConfig{.load_size = vehicle.load_size, .face_law = law, .draft = draft, .turbulence = kTurbulence, .width = what.width, .seed = seed + 100000}));
  const Knot begin = table->at(0);
  plant.reset(stateOf(vehicle, begin));
  Truth truth(vehicle);
  truth.know(what.stops.front().base.force);
  lab::JointOnboard onboard(plant, vehicle, effects);
  WholeLaw          flyer(vehicle);
  flyer.fly(std::make_shared<Designs>(Designs{table, {}, {}}), 0.0);

  const auto look = [&](double now) -> std::optional<Seen> {
    if (!joint) {
      return truth.look(plant, now);
    }
    onboard.step(now);
    const auto formation = onboard.joint.formation();
    if (!formation) {
      return std::nullopt;
    }
    Seen seen{now, onboard.joint.time(), *formation, onboard.joint.outside(), onboard.joint.learnt(), {}, {}};
    for (int i = 0; i < 4; ++i) {
      const auto own = onboard.uavs[i].state();
      seen.heard[i] = {own ? own->attitude : seen.learnt.uavs[i].attitude, own ? own->rate : Vec3(Vec3::Zero()), onboard.felt[i].rotor_speeds};
    }
    return seen;
  };
  Flight f;
  for (int k = joint ? 3000 : 0; k > 0; --k) {
    if (const auto seen = look(-0.001 * k); seen && k < 300) {
      flyer.step(*seen, false);
    }
  }
  const Vec3            half = vehicle.load_size / 2;
  std::array<double, 8> y{}, z{};
  std::array<double, 4> side{};
  long                  count = 0;
  for (long k = 0; k < std::lround(what.duration / Plant::kStep); ++k) {
    const double now = static_cast<double>(k) * Plant::kStep;
    const auto   seen = look(now);
    if (!seen) {
      f.lost = "blind";
      break;
    }
    const Thrusts thrusts = flyer.step(*seen, false);
    plant.step(thrusts);
    f.until = now;
    if (k % 5 != 0) {
      continue;
    }
    const State              x = plant.formation();
    const Knot               want = table->at(now);
    const Vec3               p = part(x, at::position);
    const Eigen::Quaterniond q = attitude(x);
    if (!x.allFinite() || (p - want.x.load.p).norm() > 1.5) {
      f.lost = "away";
      break;
    }
    if (want.x.load.q.angularDistance(q) > 1.2) {
      f.lost = "turned";
      break;
    }
    const bool counts = now > kRest;
    count += counts;
    for (int c = 0; c < 8; ++c) {
      const Vec3 at = Vec3(c & 1 ? 1 : -1, c & 2 ? 1 : -1, c & 4 ? 1 : -1).cwiseProduct(half), off = p + q * at - want.x.load.p - want.x.load.q * at;
      if (counts) {
        y[c] += off.y() * off.y(), z[c] += off.z() * off.z(), f.corner_most = std::max(f.corner_most, std::abs(off.y()));
      }
    }
    for (int i = 0; i < 4; ++i) {
      const UavState u = plant.uav(i);
      const Vec3     hook = p + q * vehicle.load_hooks[i], along = -part(x, at::cable(i));
      double         thrust = 0;
      for (const double speed : plant.rotorSpeeds(i)) {
        thrust += vehicle.thrustOf(speed);
      }
      if (counts) {
        const double off = u.position.y() - want.x.uav[i].p.y();
        side[i] += off * off, f.uav_most = std::max(f.uav_most, std::abs(off));
      }
      f.tension = std::min(f.tension, plant.tension(i)), f.thrust = std::max(f.thrust, thrust);
      for (double s = 0.1; s < vehicle.cable_length; s += 0.1) {
        const Vec3 out = (q.conjugate() * (hook + s * along - p)).cwiseAbs() - half;
        f.clear = std::min(f.clear, out.cwiseMax(0.0).norm() + std::min(out.maxCoeff(), 0.0));
      }
      for (int j = 0; j < i; ++j) {
        if ((u.position - plant.uav(j).position).norm() < vehicle.span()) {
          f.lost = "aircraft";
        }
      }
      if (what.width > 0 && std::abs(u.position.y()) + vehicle.span() / 2 > what.width / 2) {
        f.lost = "wall";
      }
    }
    if (f.clear < 0) {
      f.lost = "cable";
    }
    if (film != nullptr && k % 40 == 0) {
      *film << now << ' ' << p.transpose() << ' ' << q.w() << ' ' << q.vec().transpose();
      for (int i = 0; i < 4; ++i) {
        const UavState u = plant.uav(i);
        *film << ' ' << u.position.transpose() << ' ' << u.attitude.w() << ' ' << u.attitude.vec().transpose();
      }
      *film << '\n';
    }
    if (*f.lost != 0) {
      break;
    }
  }
  const auto rms = [&](double squares) { return std::sqrt(squares / static_cast<double>(std::max(count, 1L))); };
  f.corner = rms(*std::ranges::max_element(y)), f.corner_z = rms(*std::ranges::max_element(z)), f.uav = rms(*std::ranges::max_element(side));
  return f;
}

}  // namespace

int main(int argc, char** argv)
{
  if (argc != 8) {
    std::cerr << "usage: piano_hover flat|spread|compact|roll DRAFT whole_wind|normal_wind truth|joint sharp|mixed|gentle FIRST LAST\n";
    return 2;
  }
  const std::string name = argv[1], law = argv[3], known = argv[4], kind = argv[5];
  const double      draft = std::atof(argv[2]);
  const Vehicle     vehicle = Vehicle::load(GRAND_FILE);
  Weights           weights;
  if (kind == "gentle") {
    weights.load_p = weights.gentle;
  } else if (kind == "sharp") {
    weights.gentle = weights.load_p;
  }
  try {
    const Case what = prepare(vehicle, name, draft, law, weights);
    const auto table = std::make_shared<const HoverTable>(vehicle, what.stops, weights);
    if (std::getenv("SHOW") != nullptr) {
      for (const auto& stop : {what.stops.front(), what.stops[what.stops.size() / 2]}) {
        std::fprintf(stderr, "t %.1f, air on the load %.1f %.1f %.1f N\n", stop.time, stop.base.force.x(), stop.base.force.y(), stop.base.force.z());
        for (int i = 0; i < 4; ++i) {
          const Vec3 p = stop.knot.x.uav[i].p - stop.knot.x.load.p;
          std::fprintf(stderr, "  aircraft %d at %.2f %.2f %.2f, thrust %.0f N, pull %.0f N\n", i + 1, p.x(), p.y(), p.z(), stop.knot.x.push[i].thrust,
                       Model(vehicle).pull(stop.knot.x.load, stop.knot.x.uav[i], i, {}).tension);
        }
      }
    }
    for (int seed = std::atoi(argv[6]); seed <= std::atoi(argv[7]); ++seed) {
      std::unique_ptr<std::ofstream> film;
      if (const char* file = std::getenv("FILM"); file != nullptr) {
        film = std::make_unique<std::ofstream>(file);
      }
      const Flight f = fly(vehicle, what, table, draft, law, known == "joint", static_cast<unsigned>(seed), film.get());
      std::printf("%s,%g,%s,%s,%s,%d,%s,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.0f\n", name.c_str(), draft, law.c_str(), known.c_str(), kind.c_str(), seed,
                  *f.lost != 0 ? f.lost : "-", f.until, 100 * f.corner, 100 * f.corner_z, 100 * f.uav, 100 * f.corner_most, 100 * f.uav_most, 100 * what.expected.corner,
                  100 * *std::ranges::max_element(what.expected.aircraft), f.tension, 100 * f.clear, f.thrust);
      std::fflush(stdout);
    }
  } catch (const std::exception& error) {
    std::cerr << "piano_hover: " << error.what() << '\n';
    return 1;
  }
}
