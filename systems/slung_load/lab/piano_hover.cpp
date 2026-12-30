// A grand piano at rest and on its way from flat to its side, in MuJoCo, in the wind that the aircraft make themselves.
//   piano_hover CASE DRAFT FACE_LAW KNOWN GAIN FIRST_SEED LAST_SEED
// CASE: flat (hall), spread, compact (on its side, corridor of PASSAGE, 1.5 m), roll (hall, flat to its side and back in 15 s each).
// corner: half way round one of SIZE m; room: in a square of SIZE m; both at YAW degrees. round: from one arm of such a corner into the other, at SPEED m/s at most.
// KNOWN: truth (its forces 0.3 s late), or joint (JointFilter on all sensors, in the harsh world). GAIN: sharp, mixed (as the law likes), gentle.
#include "joint_onboard.h"
#include "piano_places.h"

#include "slung_load/holding.h"
#include "slung_load/hover_gain.h"
#include "slung_load/route.h"
#include "slung_load/whole_law.h"

#include <Eigen/Eigenvalues>

#include <chrono>
#include <complex>
#include <cstdio>
#include <iostream>
#include <string>

using namespace slung_load;
using namespace slung_load::whole;

namespace {

const LoadShape& shape()
{
  static const LoadShape piano = LoadShape::load(GRAND_FILE);
  return piano;
}

constexpr double kRollTime = 15.0, kRest = 5.0, kHover = 60.0;
constexpr double kFor = 0.5;  // m/s, the draft that a formation is chosen for

/// A number from the environment, to try something out.
double knob(const char* name, double usual)
{
  const char* given = std::getenv(name);
  return given != nullptr ? std::atof(given) : usual;
}

struct Case
{
  std::vector<HoverTable::Stop> stops;
  double                        duration{kHover}, safety{0};  ///< safety: of the worst place
  std::optional<Room>           room{};
  Sway                          expected{};
};

RestingAir jets(const Vehicle& vehicle, const std::string& law)
{
  const auto room = std::make_shared<RoomAir>(vehicle, RoomAirConfig{.shape = shape(), .face_law = law, .draft = kFor, .turbulence = knob("TURBULENCE", 0.25)});
  return [room](const World& x) {
    const auto moving = [](const Body& b) { return Moving{b.p, b.v, b.q, b.w}; };
    AirScene   scene;
    scene.load = moving(x.load);
    for (int i = 0; i < 4; ++i) {
      scene.uav[i] = moving(x.uav[i]), scene.thrust[i] = x.push[i].thrust;
    }
    return room->meanOnLoad(scene);
  };
}

Sway swayOf(const Vehicle& vehicle, const Hold& hold, double draft, const std::string& law, const Weights& weights)
{
  const Harsh     harsh = harshWorld();
  const HoverGain gain = hoverGain(slopes(Model(vehicle), hold.knot, {.force = hold.air.force}), weights);
  return expectedSway(vehicle, hold, gain.x, gain.d, {.shape = shape(), .face_law = law, .draft = draft, .turbulence = knob("TURBULENCE", 0.25)}, harsh.rotor_drag, harsh.inflow);
}

HoverTable::Stop stop(double time, const Hold& hold)
{
  return {time, hold.knot, {.force = hold.air.force}};
}

/// From one arm of a corner into the other, SAFE (7) deviations from trouble. With ROUTE=file the way is read from there, and written there if there is none yet.
Case goRound(const Vehicle& vehicle, Case made, HoldAsk ask, const std::string& law, const Weights& weights)
{
  constexpr double  kArm = 2.4;  // m, from the inner edge, where it begins and ends
  const double      middle = knob("SIZE", 2.0) / 2 - shape().reach(ask.attitude, Vec3::UnitY()).mean();
  std::vector<Hold> way;
  const char*       file = std::getenv("ROUTE");
  if (std::ifstream in(file != nullptr ? file : ""); in >> made.safety) {
    for (Eigen::Matrix<double, 19, 1> row; std::ranges::all_of(row, [&](double& each) { return static_cast<bool>(in >> each); });) {
      const Vec3               at = row.head<3>();
      const Eigen::Quaterniond turn = Eigen::Quaterniond(row[3], row[4], row[5], row[6]).normalized();
      Hold                     hold{.pulls = Eigen::Map<const Eigen::Matrix<double, 3, 4>>(row.data() + 7)};
      hold.knot = restingWith(vehicle, at, turn, hold.pulls), hold.air = ask.air(hold.knot.x);
      way.push_back(hold);
    }
  } else {
    const auto  before = std::chrono::steady_clock::now();
    const RouteAsk asked{.hold = ask, .start = {{-kArm, middle}, 0}, .goal = {{middle, -kArm}, -std::numbers::pi / 2},
                         .sway = [&](const Hold& hold) { return swayOf(vehicle, hold, kFor, law, weights); }, .safe = knob("SAFE", 7), .budget = static_cast<int>(knob("BUDGET", 2000))};
    const Route route = smoothed(vehicle, asked, findRoute(vehicle, asked), static_cast<int>(knob("SMOOTH", 60)));
    std::fprintf(stderr, "%zu stops, at the worst %.1f deviations from trouble; %d steps, %.1f s %s\n", route.stops.size(), route.worst, route.steps,
                 std::chrono::duration<double>(std::chrono::steady_clock::now() - before).count(), route.why);
    if (route.stops.empty()) {
      throw std::runtime_error("no way round this corner was found");
    }
    for (const Stopover& stop : route.stops) {
      way.push_back(stop.held.hold);
    }
    made.safety = route.worst;
    if (file != nullptr) {
      std::ofstream out(file);
      out.precision(12);
      out << route.worst << '\n';
      for (const Hold& hold : way) {
        const Body& load = hold.knot.x.load;
        out << load.p.transpose() << ' ' << load.q.w() << ' ' << load.q.vec().transpose() << ' ' << hold.pulls.reshaped().transpose() << '\n';
      }
    }
  }
  std::vector<double> gone{0.0};  // m, of the aircraft that goes farthest
  for (size_t n = 1; n < way.size(); ++n) {
    double most = 0;
    for (int i = 0; i < 4; ++i) {
      most = std::max(most, (way[n].knot.x.uav[i].p - way[n - 1].knot.x.uav[i].p).norm());
    }
    gone.push_back(gone.back() + std::max(most, 1e-3));
  }
  const double takes = std::numbers::pi / 2 * gone.back() / knob("SPEED", 0.3);  // slow at both ends
  for (size_t n = 0; n < way.size(); ++n) {
    made.stops.push_back(stop(kRest + takes * std::acos(std::clamp(1 - 2 * gone[n] / gone.back(), -1.0, 1.0)) / std::numbers::pi, way[n]));
  }
  made.duration = takes + 2 * kRest;
  std::fprintf(stderr, "%.1f m in %.0f s\n", gone.back(), takes);
  return made;
}

Case prepare(const Vehicle& vehicle, const std::string& name, double draft, const std::string& law, const Weights& weights)
{
  constexpr std::array kCases{"flat", "spread", "compact", "roll", "corner", "room", "round"};
  if (std::ranges::find(kCases, name) == kCases.end()) {
    throw std::invalid_argument("no case '" + name + "'");
  }
  const auto attitude = [&](double deg) { return Eigen::Quaterniond(Eigen::AngleAxisd(deg * std::numbers::pi / 180, Vec3::UnitX()) * vehicle.load_lies); };
  const double side = knob("SIDE", 90);  // 90: the curved side is up, -90: the straight one
  HoldAsk    ask{.attitude = attitude(name == "flat" ? 0 : side), .position = Vec3(0, 0, 3), .shape = shape(), .air = jets(vehicle, law)};
  Case       made;
  if (name == "spread" || name == "compact") {
    made.room = Room::passage(knob("PASSAGE", 1.5));
    ask.reach = name == "compact" ? 1.5 + vehicle.span() / 2 : 0.0;
    ask.position.y() = -shape().reach(ask.attitude, Vec3::UnitY()).mean();  // in the middle between the walls
  }
  std::vector<Hold> all;
  const double      size = knob("SIZE", 2.0);
  if (name == "round") {
    made.room = ask.room = Room::corner(size);
    return goRound(vehicle, made, ask, law, weights);
  }
  if (name == "corner" || name == "room") {  // half way round, or somewhere on a turn; as a whole wherever there is most room
    made.room = name == "room" ? Room::square(size) : Room::corner(size);
    ask.attitude = Eigen::Quaterniond(Eigen::AngleAxisd(knob("YAW", -45) * std::numbers::pi / 180, Vec3::UnitZ()) * ask.attitude);
    double best = -1e9;
    for (double x = -1; x < size; x += 0.02) {
      for (double y = -1; y < size; y += 0.02) {
        const double least = made.room->gap(shape().shadow({x, y, 0}, ask.attitude));
        if (least > best) {
          best = least, ask.position.head<2>() << x, y;
        }
      }
    }
    std::fprintf(stderr, "the piano by itself has %.0f cm on all sides\n", 100 * best);
  }
  ask.room = made.room;
  for (const double margin : {0.0, 0.05, 0.10, 0.15, 0.20}) {  // m, that they keep from the walls
    ask.keep = margin;
    std::ranges::move(holds(vehicle, ask, made.room ? 40 : 60, 1), std::back_inserter(all));
    if (!made.room) {
      break;
    }
  }
  std::vector<std::pair<double, size_t>> order;
  for (size_t k = 0; k < all.size(); ++k) {
    try {
      order.emplace_back(-safetyOf(vehicle, all[k], shape(), made.room, swayOf(vehicle, all[k], kFor, law, weights)).index, k);
    } catch (const std::runtime_error&) {
    }
  }
  std::ranges::sort(order);
  if (order.empty()) {
    throw std::runtime_error("nothing holds it: " + name);
  }
  if (name != "roll") {
    if (const double index = knob("INDEX", 0); index > 0) {  // not the safest but one that is this safe, to see what the number is worth
      std::ranges::sort(order, {}, [&](const auto& each) { return std::abs(-each.first - index); });
    }
    const Hold& best = all[order[0].second];
    made.stops = {stop(0, best)};
    made.expected = swayOf(vehicle, best, draft, law, weights);
    const Safety safety = safetyOf(vehicle, best, shape(), made.room, swayOf(vehicle, best, kFor, law, weights));
    made.safety = safety.index;
    std::fprintf(stderr, "%zu formations; the safest is %.1f deviations from trouble at %.1f m/s (%s)\n", all.size(), safety.index, kFor, safety.what);
    return made;
  }
  // from its side down to flat, a little at a time; the first of the best that gets there without a jump
  constexpr double kDegrees = 2.0, kJump = 0.1 * kDegrees;  // m of an aircraft
  for (const auto& [_, k] : order) {
    std::vector<Hold> way{all[k]};
    for (double deg = 90 - kDegrees; deg > -1e-9; deg -= kDegrees) {
      ask.attitude = attitude(deg * side / 90);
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
  double      rocking{0}, drifting{0};              ///< deg/s, RMS of the rates of an aircraft across its thrust; cm/s, of the piano against its way
};

Flight fly(const Vehicle& vehicle, const Case& what, const std::shared_ptr<const HoverTable>& table, double draft, const std::string& law, bool joint, unsigned seed,
           std::ostream* film)
{
  Effects effects{.rotor_lag = true, .noise = joint && knob("NOISE", 1) > 0, .mismatch = joint && knob("MISMATCH", 1) > 0, .seed = seed, .harsh = harshWorld()};
  effects.harsh.stiffer = knob("STIFFER", effects.harsh.stiffer), effects.harsh.fix_wander = knob("WANDER", effects.harsh.fix_wander);
  effects.harsh.imu_noise = knob("IMU", effects.harsh.imu_noise);
  if (!joint) {
    effects.harsh.stiffer = 1, effects.harsh.substeps = 1, effects.harsh.fix_wander = 0;
  }
  Plant plant(vehicle, MODEL_FILE, effects,
              std::make_unique<RoomAir>(vehicle, RoomAirConfig{.shape = shape(), .face_law = law, .draft = draft, .turbulence = knob("TURBULENCE", 0.25), .room = what.room, .seed = seed + 100000}));
  const Knot begin = table->at(0);
  plant.reset(stateOf(vehicle, begin));
  Truth truth(vehicle);
  truth.know(what.stops.front().base.force);
  lab::JointOnboard onboard(plant, vehicle, effects, {}, indoors());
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
  const std::vector<Vec3>& corners = shape().corners();
  std::vector<double>   y(corners.size()), z(corners.size());
  std::array<double, 4> side{};
  long                  count = 0;
  double                rocks = 0, drifts = 0;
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
    drifts += counts ? (part(x, at::velocity) - want.x.load.v).squaredNorm() : 0.0;
    for (size_t c = 0; c < corners.size(); ++c) {
      const Vec3 at = corners[c], off = p + q * at - want.x.load.p - want.x.load.q * at;
      if (counts) {
        y[c] += off.y() * off.y(), z[c] += off.z() * off.z(), f.corner_most = std::max(f.corner_most, std::abs(off.y()));
      }
    }
    if (what.room && what.room->gap(shape().shadow(p, q)) < 0) {
      f.lost = "piano";
    }
    std::array<std::vector<Vec3>, 4> cable;
    for (int i = 0; i < 4; ++i) {
      const UavState u = plant.uav(i);
      const Vec3     hook = p + q * vehicle.load_hooks[i], along = -part(x, at::cable(i));
      double         thrust = 0;
      for (const double speed : plant.rotorSpeeds(i)) {
        thrust += vehicle.thrustOf(speed);
      }
      if (counts) {
        const double off = u.position.y() - want.x.uav[i].p.y();
        rocks += (u.rate.head<2>() - want.x.uav[i].w.head<2>()).squaredNorm() / 4, side[i] += off * off, f.uav_most = std::max(f.uav_most, std::abs(off));
      }
      f.tension = std::min(f.tension, plant.tension(i)), f.thrust = std::max(f.thrust, thrust);
      for (double s = 0.1; s < vehicle.cable_length; s += 0.1) {
        const Vec3 at = hook + s * along;
        f.clear = std::min(f.clear, shape().distance(q.conjugate() * (at - p)));
        if (what.room && what.room->gap(at) < 0) {
          f.lost = "cable to wall";
        }
        cable[i].push_back(at);
      }
      for (int j = 0; j < i; ++j) {
        const Vec3 from = cable[j].front(), way = cable[j].back() - from;
        for (const Vec3& at : cable[i]) {
          if ((at - from - std::clamp((at - from).dot(way) / way.squaredNorm(), 0.0, 1.0) * way).norm() < 0.02) {
            f.lost = "cables";
          }
        }
      }
      if (shape().near(q.conjugate() * (u.position - p), vehicle.span()) < vehicle.span() / 2) {
        f.lost = "aircraft to piano";
      }
      for (int j = 0; j < i; ++j) {
        if ((u.position - plant.uav(j).position).norm() < vehicle.span()) {
          f.lost = "aircraft";
        }
      }
      if (what.room && what.room->gap(u.position) < vehicle.span() / 2) {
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
  f.rocking = rms(rocks) * 180 / std::numbers::pi, f.drifting = 100 * rms(drifts);
  return f;
}

}  // namespace

int main(int argc, char** argv)
{
  if (argc != 8) {
    std::cerr << "usage: piano_hover flat|spread|compact|roll|corner|room|round DRAFT whole_wind|normal_wind truth|joint sharp|mixed|gentle FIRST LAST\n";
    return 2;
  }
  const std::string name = argv[1], law = argv[3], known = argv[4], kind = argv[5];
  const double      draft = std::atof(argv[2]);
  Vehicle           vehicle = Vehicle::load(GRAND_FILE);
  if (const char* hooks = std::getenv("HOOKS"); hooks != nullptr) {
    lab::tie(vehicle, hooks);
  }
  Weights           weights = sailWeights();
  weights.load_v = knob("W_load_v", weights.load_v), weights.load_tilt = knob("W_load_tilt", weights.load_tilt), weights.load_rate = knob("W_load_rate", weights.load_rate);
  weights.uav_p = knob("W_uav_p", weights.uav_p), weights.uav_v = knob("W_uav_v", weights.uav_v), weights.uav_tilt = knob("W_uav_tilt", weights.uav_tilt);
  weights.uav_rate = knob("W_uav_rate", weights.uav_rate), weights.thrust = knob("W_thrust", weights.thrust), weights.torque = knob("W_torque", weights.torque);
  weights.thrust_slew = knob("W_thrust_slew", weights.thrust_slew), weights.torque_slew = knob("W_torque_slew", weights.torque_slew);
  weights.tension = knob("W_tension", weights.tension), weights.gentle = knob("W_gentle", weights.gentle), weights.force_time = knob("W_force_time", weights.force_time);
  if (kind == "gentle") {
    weights.load_p = weights.gentle;
  } else if (kind == "sharp") {
    weights.gentle = weights.load_p;
  }
  try {
    const Case what = prepare(vehicle, name, draft, law, weights);
    const auto table = std::make_shared<const HoverTable>(vehicle, what.stops, weights);
    if (std::getenv("MODES") != nullptr) {
      const Slopes s = slopes(Model(vehicle), what.stops[0].knot, what.stops[0].base);
      const auto   show = [](const char* which, const Eigen::Matrix<double, kX, kX>& a) {
        const Eigen::EigenSolver<Eigen::Matrix<double, kX, kX>> modes(a);
        for (int k = 0; k < kX; ++k) {
          const std::complex<double> rate = std::log(modes.eigenvalues()[k]) / kDesignStep;
          if (rate.imag() > 0.1 && std::abs(rate) < 25 && -rate.real() / std::abs(rate) < 0.5) {
            const auto   v = modes.eigenvectors().col(k);
            const auto   size = [&](int at, int n, double unit) { return unit * v.segment(at, n).norm(); };
            double       most = size(0, 3, 100) + size(6, 3, 57.3);
            for (int i = 0; i < 4; ++i) {
              most = std::max(most, size(uavAt(i), 3, 100) + size(uavAt(i) + 6, 2, 57.3));
            }
            std::fprintf(stderr, "%s %5.2f Hz, damping %.2f: piano %5.2f cm (x %.1f y %.1f z %.1f), turns %5.2f deg (%.1f %.1f %.1f); aircraft cm/deg", which, std::abs(rate) / (2 * std::numbers::pi),
                         -rate.real() / std::abs(rate), size(0, 3, 1000 / most), size(0, 1, 1000 / most), size(1, 1, 1000 / most), size(2, 1, 1000 / most), size(6, 3, 573 / most), size(6, 1, 573 / most),
                         size(7, 1, 573 / most), size(8, 1, 573 / most));
            for (int i = 0; i < 4; ++i) {
              std::fprintf(stderr, " %.2f/%.2f", size(uavAt(i), 3, 1000 / most), size(uavAt(i) + 6, 2, 573 / most));
            }
            std::fprintf(stderr, "\n");
          }
        }
      };
      show("free  ", s.x);
      show("closed", s.x - s.u * hoverGain(s, weights).x);
    }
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
      std::printf("%s,%g,%s,%s,%s,%d,%s,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.0f,%.1f,%.1f,%.2f\n", name.c_str(), draft, law.c_str(), known.c_str(), kind.c_str(), seed,
                  *f.lost != 0 ? f.lost : "-", f.until, 100 * f.corner, 100 * f.corner_z, 100 * f.uav, 100 * f.corner_most, 100 * f.uav_most, 100 * what.expected.corner,
                  100 * *std::ranges::max_element(what.expected.aircraft), f.tension, 100 * f.clear, f.thrust, f.rocking, f.drifting, what.safety);
      std::fflush(stdout);
    }
  } catch (const std::exception& error) {
    std::cerr << "piano_hover: " << error.what() << '\n';
    return 1;
  }
}
