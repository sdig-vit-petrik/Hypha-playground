/// How well the load is known: JointFilter against LoadFilter on the same samples, each at the time its estimate is of.
///   [PLANS=wide] [LAW=baseline] joint_error SCENARIO[,...] FIRST LAST [VARIANT,...]
/// The flights are those of Hold (a second each), or of the baseline as it flies on the bench. The filters only listen.

#include "baseline.h"
#include "bench.h"
#include "hold.h"
#include "joint_onboard.h"

#include <iostream>
#include <map>

using namespace slung_load;
using namespace slung_load::lab;
using test::Part;

namespace {

/// What one filter made of one flight.
struct Sum
{
  double squares{0}, worst{0}, speed{0}, turn{0}, nees{0}, tension{0}, bound{0};
  long   n{0}, missing{0};
  std::vector<double> nees_all;
  void add(const State& says, const State& truth)
  {
    const double off = (part(says, at::position) - part(truth, at::position)).squaredNorm();
    squares += off, worst = std::max(worst, std::sqrt(off)), ++n;
    speed += (part(says, at::velocity) - part(truth, at::velocity)).squaredNorm();
    turn += rotationVector(attitude(says) * attitude(truth).conjugate()).squaredNorm();
    for (int i = 0; i < 4; ++i) {
      tension += std::pow(says[at::tension(i)] - truth[at::tension(i)], 2) / 4;
    }
  }
};

struct Variant
{
  std::string                       name;
  std::function<void(JointTuning&)> set;
};

const std::vector<Variant>& variants()
{
  static const std::vector<Variant> all{
    {"joint", [](JointTuning&) {}},
    {"no_wander", [](JointTuning& t) { t.wander = 0; }},
    {"wander20", [](JointTuning& t) { t.wander = 0.02; }},
    {"no_rotors", [](JointTuning& t) { t.inflow = t.rotor_drag = 0; }},
    {"no_lengths", [](JointTuning& t) { t.length = 0; }},
    {"no_give", [](JointTuning& t) { t.give = 0; }},
    {"no_ranges_off", [](JointTuning& t) { t.range_off = 0; }},
    {"no_push", [](JointTuning& t) { t.push = 0; }},
    {"no_blame", [](JointTuning& t) { t.blame = 1e9; }},
    {"no_loud", [](JointTuning& t) { t.loudness = false; }},
    {"no_damping", [](JointTuning& t) { t.damping = false; }},
    {"no_thrust", [](JointTuning& t) { t.thrust = 0; }},
    {"pair", [](JointTuning&) {}},
    {"trusting", [](JointTuning& t) { t = trusting(); }},
    {"kind", [](JointTuning& t) { t.wander = 0, t.range_off = 0; }},
    {"kind_cell", [](JointTuning& t) { t.wander = 0, t.range_off = 0, t.cell = 0.05; }},
    {"kind_more", [](JointTuning& t) { t.wander = 0, t.range_off = 0, t.cell = 0.05, t.uav_push = 0.3, t.push = 0.3, t.inflow = t.rotor_drag = 0, t.load_force = 0.2, t.uav_force = 0.2; }},
    {"cell1", [](JointTuning& t) { t.cell = 0.1; }},
    {"cell1w1", [](JointTuning& t) { t.cell = 0.1, t.wander = 0.01; }},
    {"no_turns", [](JointTuning& t) { t.turns = false; }},
    {"no_tails", [](JointTuning& t) { t.tails = 0; }},
    {"cell2", [](JointTuning& t) { t.cell = 0.2; }},
    {"cell5", [](JointTuning& t) { t.cell = 0.5; }},
    {"cell10", [](JointTuning& t) { t.cell = 1; }},
    {"cell5nb", [](JointTuning& t) { t.cell = 0.5, t.blame = 1e9; }},
    {"cell2nb", [](JointTuning& t) { t.cell = 0.2, t.blame = 1e9; }},
    {"cell3u1", [](JointTuning& t) { t.cell = 0.3, t.uav_push = 1; }},
    {"cell3slow", [](JointTuning& t) { t.cell = 0.3, t.cell_time = 20; }},
    {"cable1push2", [](JointTuning& t) { t.cable_noise = 0.0015, t.push = 2; }},
    {"known", [](JointTuning& t) { t.wander = t.range_off = t.inflow = t.rotor_drag = t.push = t.uav_push = t.cell = 0, t.uav_force = t.load_force = 0.1, t.cable_noise = 1e-3; }},
    {"known_not_air", [](JointTuning& t) { t.wander = t.range_off = t.inflow = t.rotor_drag = 0; }},
    {"no_uav_push", [](JointTuning& t) { t.uav_push = 0; }},
    {"uav_push1", [](JointTuning& t) { t.uav_push = 1; }},
    {"uav_push_slow", [](JointTuning& t) { t.uav_push_time = 1; }},
    {"uav_push_fast", [](JointTuning& t) { t.uav_push_time = 0.1; }},
    {"wind_slow", [](JointTuning& t) { t.wind_time = 20; }},
    {"push2", [](JointTuning& t) { t.push = 2; }},
    {"push_slow", [](JointTuning& t) { t.push_time = 1; }},
    {"uav3", [](JointTuning& t) { t.uav_force = 3; }},
    {"load3", [](JointTuning& t) { t.load_force = 3; }},
    {"cable1", [](JointTuning& t) { t.cable_noise = 0.0015; }},
    {"cable6", [](JointTuning& t) { t.cable_noise = 0.006; }},
    {"spin1", [](JointTuning& t) { t.spin_up = 1; }},
    {"blame100", [](JointTuning& t) { t.blame = 100; }},
    {"blame20", [](JointTuning& t) { t.blame = 20; }},
    {"uav_blind", [](JointTuning& t) { t.uav_force = 1e4; }},
  };
  return all;
}

/// More than the bench has: small lies, and what falls silent.
std::vector<Scenario> more()
{
  std::vector<Scenario> all = scenarios();
  const auto            base = [&](const std::string& name) { return *std::ranges::find(scenarios(), name, &Scenario::name); };
  const auto            with = [&](const std::string& of, const std::string& name, std::function<void(test::Conditions&)> also) {
    Scenario s = base(of);
    s.name = name;
    s.happens = [before = s.happens, also](test::Conditions& c) { before(c), also(c); };
    all.push_back(s);
  };
  for (const std::string of : {"loop", "real_loop"}) {
    with(of, of + "_plus2", test::lie(5.0, 1, 2));
    with(of, of + "_minus2", test::lie(5.0, 1, -2));
    with(of, of + "_plus3", test::lie(5.0, 1, 3));
    with(of, of + "_zero", test::lie(5.0, 0, 0));
    with(of, of + "_half", test::lie(5.0, 0.5, 0));
    with(of, of + "_no_cell", test::silence(Part::cell, 5.0));
    with(of, of + "_no_cells", [](test::Conditions& c) { c.silent = [](double now, Part what, int) { return what == Part::cell && now > 5; }; });
    with(of, of + "_no_imu", test::silence(Part::load_imu, 5.0));
    with(of, of + "_no_imu_soon", test::silence(Part::load_imu, 5.0, 5.35));
    with(of, of + "_no_ranges", [](test::Conditions& c) { c.silent = [](double, Part what, int) { return what == Part::range; }; });
    with(of, of + "_no_aircraft", test::silence(Part::odometry, 5.0));
    with(of, of + "_no_fix", test::silence(Part::fix, 5.0));
    if (of != "loop") {
      with(of, of + "_cut", base("loop_cut").happens);
    }
    if (of != "loop") {
      with(of, of + "_dead", base("loop_dead").happens);
    }
  }
  return all;
}

}  // namespace

int main(int argc, char** argv)
{
  const std::vector<Scenario> scenarios = more();
  if (argc < 4) {
    for (const Scenario& s : scenarios) {
      std::printf("%s ", s.name.c_str());
    }
    return 2;
  }
  const std::string which = "," + std::string(argv[1]) + ",", what = "," + std::string(argc > 4 ? argv[4] : "pair,joint") + ",";
  const Vehicle     vehicle = Vehicle::load(VEHICLE_FILE);
  const bool        baseline = std::getenv("LAW") != nullptr, each = std::getenv("EACH") != nullptr;
  std::vector<Variant> chosen;
  for (const Variant& v : variants()) {
    if (what == ",all," || what.find("," + v.name + ",") != std::string::npos) {
      chosen.push_back(v);
    }
  }
  std::printf("%-22s%-14s%7s%7s%8s%8s%8s%8s%8s%8s%7s%7s%8s%8s\n", "scenario", "filter", "flights", "there%", "cm", "worst", "cm/s", "deg", "N", "bound", "NEES", "<95%", "mass%",
              "p50us");
  for (const Scenario& scenario : scenarios) {
    if (which.find("," + scenario.name + ",") == std::string::npos) {
      continue;
    }
    std::map<std::string, std::array<double, 13>> rows;
    int                                           flights = 0;
    for (int seed = std::atoi(argv[2]); seed <= std::atoi(argv[3]); ++seed) {
      test::Conditions c{.effects = everyEffect(static_cast<unsigned>(seed))};
      scenario.happens(c);
      std::deque<JointOnboard> rigs;
      std::vector<Sum>         sums(chosen.size());
      std::vector<std::vector<double>> micros(chosen.size());
      Sum                      old;
      const auto               feed = [&](JointOnboard& rig, double now) { rig.step(now); };
      double                   mass = 0;
      const auto               watch = [&](double now, const Plant& plant, const Thrusts&, const Sight&) {
        if (rigs.empty()) {
          for (const Variant& v : chosen) {
            JointTuning t;
            v.set(t);
            rigs.emplace_back(plant, vehicle, c.effects, v.name == "pair" ? std::nullopt : std::optional(t));
            if (c.silent) {
              rigs.back().silent = [&, then = c.silent](double at, Part p, int i) { return at >= 0 && then(at, p, i); };
            }
            for (long k = 3000; k > 0; --k) {
              feed(rigs.back(), now - 0.001 * static_cast<double>(k));
            }
          }
          mass = plant.loadMass();
        }
        const bool  even = rigs.front().k % 2 == 0;
        const State truth = plant.formation();
        for (size_t v = 0; v < rigs.size(); ++v) {
          feed(rigs[v], now);
          if (!even) {
            continue;
          }
          const JointPair* pair = rigs[v].single ? nullptr : &rigs[v].joint;
          const JointFilter& one = pair ? pair->doubts() : *rigs[v].single;
          const auto state = pair ? pair->formation() : one.formation();
          if (!state) {
            ++sums[v].missing;
            continue;
          }
          sums[v].add(*state, truth);
          const Vec3            off = part(*state, at::position) - part(truth, at::position);
          const Eigen::Matrix3d p = pair ? pair->placeCovariance() : Eigen::Matrix3d(one.covariance().block<3, 3>(36, 36));
          if (pair && std::getenv("SHARE") && rigs[v].k % 500 == 1) {
            std::fprintf(stderr, "%.1f share %.2f \n", now, pair->share());
          }
          const double          nees = off.dot(p.inverse() * off) / 3;
          sums[v].nees += nees, sums[v].bound += p.trace(), sums[v].nees_all.push_back(nees);
          if (std::getenv("TRACE") != nullptr && v == 0 && rigs[0].k % (std::getenv("OFTEN") ? std::atoi(std::getenv("OFTEN")) : 100) == 1) {
            const auto& x = one.estimate();
            std::fprintf(stderr, "%.2f off %.1f cm (%.1f) mass %.3f+-%.3f push+-%.2f give %.2e inflow %.2f drag %.2f thrust %.3f %.3f cells %.2f %.2f %.2f %.2f push %.2f %.2f %.2f T %.1f/%.1f L %.4f/%.4f wind %.1f %.1f %.1f\n", now,
                         100 * off.norm(), 100 * one.deviation(), x.mass, std::sqrt(one.covariance()(100, 100)), std::sqrt(one.covariance()(99, 99)), x.give, x.inflow, x.rotor_drag, x.thrust[0], x.thrust[1], x.cell[0], x.cell[1], x.cell[2], x.cell[3],
                         x.push.x(), x.push.y(), x.push.z(), x.tension[0], plant.tension(0), x.length[0], plant.length(0), x.wind.x(), x.wind.y(), x.wind.z());
          }
        }
        if (even) {
          if (const auto state = rigs.front().load.formation()) {
            old.add(*state, truth);
            const Vec3 off = part(*state, at::position) - part(truth, at::position);
            old.nees += off.dot(rigs.front().load.estimate().p.topLeftCorner<3, 3>().inverse() * off) / 3;
            old.bound += rigs.front().load.estimate().p.topLeftCorner<3, 3>().trace();
          } else {
            ++old.missing;
          }
        }
      };
      std::unique_ptr<Law> law = baseline ? std::unique_ptr<Law>(std::make_unique<Baseline>()) : std::make_unique<Hold>();
      fly(*law, vehicle, planOf(vehicle, scenario.flight), scenario, static_cast<unsigned>(seed), watch);
      ++flights;
      const auto put = [&](const std::string& name, Sum& s, double mass_said) {
        const double n = std::max(1L, s.n), all = static_cast<double>(s.n + s.missing);
        const double inside = s.nees_all.empty() ? 0 : 100.0 * static_cast<double>(std::ranges::count_if(s.nees_all, [](double e) { return e < 2.605; })) / n;
        const std::array<double, 13> row{100.0 * s.n / all, 100 * std::sqrt(s.squares / n), 100 * s.worst, 100 * std::sqrt(s.speed / n), 57.3 * std::sqrt(s.turn / n),
                                         std::sqrt(s.tension / n), 100 * std::sqrt(s.bound / n), s.nees / n, inside, 100 * std::abs(mass_said / mass - 1), 0};
        if (each) {
          std::printf("  seed %d %-12s there %.1f %%, %.2f cm, worst %.1f, NEES %.2f, mass %.1f %% off\n", seed, name.c_str(), row[0], row[1], row[2], row[7], 100 * (mass_said / mass - 1));
        }
        auto& sum = rows[name];
        for (size_t k = 0; k < row.size(); ++k) {
          sum[k] += row[k];
        }
      };
      put(" LoadFilter", old, rigs.front().load.outside().load_mass);
      for (size_t v = 0; v < rigs.size(); ++v) {
        put(chosen[v].name, sums[v], (rigs[v].single ? rigs[v].single->outside() : rigs[v].joint.outside()).load_mass);
        if (std::getenv("BLAME") != nullptr) {
          std::printf("  seed %d blamed:", seed);
          for (int b : (rigs[v].single ? *rigs[v].single : rigs[v].joint.doubts()).blamed()) {
            std::printf(" %d", b);
          }
          std::printf("  (doubted %.1f s)\n", rigs[v].doubted);
        }
      }
    }
    for (const auto& [name, sum] : rows) {
      std::printf("%-22s%-14s%7d%7.1f%8.2f%8.1f%8.1f%8.2f%8.2f%8.2f%7.2f%7.1f%8.1f\n", scenario.name.c_str(), name.c_str(), flights, sum[0] / flights, sum[1] / flights, sum[2] / flights, sum[3] / flights,
                  sum[4] / flights, sum[5] / flights, sum[6] / flights, sum[7] / flights, sum[8] / flights, sum[9] / flights);
    }
    std::fflush(stdout);
  }
}
