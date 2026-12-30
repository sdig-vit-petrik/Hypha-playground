/// For looking into the law, not for judging it.   whole_look design|flight SCENARIO SEED [EVERY_MS]
#include "bench.h"
#include "whole.h"

#include <iostream>

using namespace slung_load;
using namespace slung_load::lab;
using namespace slung_load::whole;

int main(int argc, char** argv)
{
  if (argc < 4) return 2;
  const auto     from = [](const char* name, const char* other) { return std::string(std::getenv(name) != nullptr ? std::getenv(name) : other); };
  Vehicle        vehicle = Vehicle::load(from("VEHICLE", VEHICLE_FILE));  // VEHICLE=file.toml PLAN=file.csv LOAD=kg: any other
  vehicle.load_mass = std::atof(from("LOAD", std::to_string(vehicle.load_mass).c_str()).c_str());
  if (std::string(argv[1]) == "alarms") {  // alarms all|SCENARIO[,...] LAST_SEED: when is a loss found?
    for (const Scenario& each : scenarios()) {
      if (std::string(argv[2]) != "all" && ("," + std::string(argv[2]) + ",").find("," + each.name + ",") == std::string::npos) continue;
      const Plan way = planOf(vehicle, each.flight);
      const bool loss = each.name.ends_with("_cut") || each.name.ends_with("_dead");
      int        found = 0, right = 0, seeds = std::atoi(argv[3]);
      double     sum = 0, most = 0;
      for (int seed = 1; seed <= seeds; ++seed) {
        Whole            law;
        test::Conditions c{.effects = everyEffect(static_cast<unsigned>(seed))};
        each.happens(c);
        fly(law, vehicle, way, each, static_cast<unsigned>(seed));
        if (!law.law().left()) continue;
        ++found;
        if (const auto what = c.effects.cut ? c.effects.cut : c.effects.dead) {
          const Left left = law.law().design().model().left();
          right += left.without == what->aircraft && left.hangs == c.effects.dead.has_value();
          sum += law.law().lostAt() - what->from, most = std::max(most, law.law().lostAt() - what->from);
        }
      }
      if (loss) std::printf("%-20s found in %d of %d, rightly %d, after %.0f ms, %.0f at most\n", each.name.c_str(), found, seeds, right, 1e3 * sum / found, 1e3 * most);
      else std::printf("%-20s false alarms in %d of %d\n", each.name.c_str(), found, seeds);
      std::fflush(stdout);
    }
    return 0;
  }
  const auto     named = std::ranges::find(scenarios(), std::string(argv[2]), &Scenario::name);
  if (named == scenarios().end()) return 2;
  const Scenario scenario = *named;
  const Plan     plan = std::getenv("PLAN") != nullptr ? Plan::load(std::getenv("PLAN")) : planOf(vehicle, scenario.flight);
  const int      every = argc > 4 ? std::atoi(argv[4]) : 100;
  if (std::string(argv[1]) == "design") {
    const auto designs = designsFor(vehicle, plan);
    const auto show = [&](const Reference& what, const char* name) {
      const auto& d = dynamic_cast<const Design&>(what);
      std::printf("== %s\n", name);
      double worst = 0, sum = 0, tilt = 0, least = 1e9, most = 0, thrust = 0, gain = 0, near = 1e9;
      for (size_t k = 0; k < d.size(); ++k) {
        const World& x = d.knot(k).x;
        const double t = static_cast<double>(k) * Design::kStep, off = (x.load.p - part(plan.state(t), at::position)).norm();
        const Eigen::Vector4d pulls = tensions(d.model(), x, d.base(0));
        worst = std::max(worst, off), sum += off * off, gain = std::max<double>(gain, d.gainAt(t).x.cwiseAbs().maxCoeff());
        for (int i = 0; i < 4; ++i) {
          if (d.model().left().hangs && !d.model().holds(i)) continue;
          tilt = std::max(tilt, 57.3 * std::acos((x.uav[i].q * Vec3::UnitZ()).z())), thrust = std::max(thrust, x.push[i].thrust);
          if (d.model().holds(i)) least = std::min(least, pulls[i]), most = std::max(most, pulls[i]);
          for (int j = 0; j < i; ++j) if (!d.model().left().hangs || d.model().holds(j)) near = std::min(near, (x.uav[i].p - x.uav[j].p).norm());
        }
        if (every > 0 && k % (every / 5) == 0) {
          std::printf("%5.2f off %5.1f cm load tilt %3.0f |T %5.1f %5.1f %5.1f %5.1f |F %4.0f %4.0f %4.0f %4.0f |tilt %3.0f %3.0f %3.0f %3.0f\n", t, 100 * off, 57.3 * std::acos((x.load.q * Vec3::UnitZ()).z()),
            pulls[0], pulls[1], pulls[2], pulls[3], x.push[0].thrust, x.push[1].thrust, x.push[2].thrust, x.push[3].thrust,
            57.3 * std::acos((x.uav[0].q * Vec3::UnitZ()).z()), 57.3 * std::acos((x.uav[1].q * Vec3::UnitZ()).z()), 57.3 * std::acos((x.uav[2].q * Vec3::UnitZ()).z()), 57.3 * std::acos((x.uav[3].q * Vec3::UnitZ()).z()));
        }
      }
      const World& end = d.knot(d.size() - 100).x;
      std::printf("hover at the end: load tilted %.0f deg; cables", 57.3 * std::acos((end.load.q * Vec3::UnitZ()).z()));
      for (int i = 0; i < 4; ++i) {
        const Pull p = d.model().pull(end.load, end.uav[i], i, d.base(0));
        if (d.model().holds(i)) std::printf(" %.0f deg %.1f N", 57.3 * std::acos(-p.direction.z()), p.tension);
      }
      std::printf("\n");
      std::printf("load off the plan %.1f cm RMS %.1f most; pulls %.1f to %.1f N; thrust to %.0f; tilt to %.0f; apart %.2f; gain %.0f\n", 100 * std::sqrt(sum / static_cast<double>(d.size())), 100 * worst, least, most, thrust, tilt, near, gain);
    };
    show(*designs->whole, "whole");
    for (int i = 0; i < 4; ++i) show(*designs->cut[i], ("cut " + std::to_string(i)).c_str()), show(*designs->dead[i], ("dead " + std::to_string(i)).c_str());
    return 0;
  }
  Whole  law;
  long   count = 0;
  double found = 1e9;
  Effects effects;
  { test::Conditions c{.effects = everyEffect(static_cast<unsigned>(std::atoi(argv[3])))}; scenario.happens(c); effects = c.effects; }
  if (effects.cut) std::printf("cut %.2f of %d\n", effects.cut->from, effects.cut->aircraft);
  if (effects.dead) std::printf("dead %.2f of %d\n", effects.dead->from, effects.dead->aircraft);
  const Result r = fly(law, vehicle, plan, scenario, static_cast<unsigned>(std::atoi(argv[3])), [&](double now, const Plant& plant, const Thrusts&, const Sight&) {
    if (law.law().lostAt() != found) { found = law.law().lostAt(); std::printf("found at %.3f: without %d, hangs %d\n", found, law.law().design().model().left().without, law.law().design().model().left().hangs); }
    for (int i = 0; i < 4; ++i) for (int j = 0; j < i; ++j) {
      const double apart = (plant.uav(i).position - plant.uav(j).position).norm();
      if (apart < 0.8) { static double said = -1; if (now > said + 0.05) std::printf("  %.3f: %d and %d are %.2f m apart; planned %.2f\n", now, i, j, apart, (law.law().design().at(now).x.uav[i].p - law.law().design().at(now).x.uav[j].p).norm()), said = now; }
    }
    if (count++ % every != 0) return;
    const State s = plant.formation();
    const Knot  want = law.law().design().at(now);
    const Vec3  p = part(plan.state(now), at::position), off = part(s, at::position) - p, by = part(s, at::position) - want.x.load.p, seen = law.law().guess().x.load.p - part(s, at::position);
    std::printf("%5.2f off %4.0f %4.0f %4.0f cm, of design %4.0f %4.0f %4.0f, seen %4.1f |T", now, 100 * off.x(), 100 * off.y(), 100 * off.z(), 100 * by.x(), 100 * by.y(), 100 * by.z(), 100 * seen.norm());
    for (int i = 0; i < 4; ++i) std::printf(" %5.1f", s[at::tension(i)]);
    std::printf(" |tilt");
    for (int i = 0; i < 4; ++i) std::printf(" %3.0f/%3.0f", 57.3 * std::acos((plant.uav(i).attitude * Vec3::UnitZ()).z()), 57.3 * std::acos((want.x.uav[i].q * Vec3::UnitZ()).z()));
    std::printf(" |uav off cm");
    for (int i = 0; i < 4; ++i) std::printf(" %4.0f", 100 * (plant.uav(i).position - want.x.uav[i].p).norm());
    std::printf(" |shove");
    for (int i = 0; i < 4; ++i) std::printf(" %4.1f", law.law().guess().d.shove[i].norm());
    std::printf(" |F");
    for (int i = 0; i < 4; ++i) std::printf(" %3.0f", law.law().guess().x.push[i].thrust);
    std::printf(" |gentle %.2f f %.1f %.1f %.1f\n", law.law().gentle(), law.law().guess().d.force.x(), law.law().guess().d.force.y(), law.law().guess().d.force.z());
  });
  std::printf("lost %d known %.2f turn %.0f deg apart %.2f m rms %.2f max %.1f end %.1f cm\n", r.lost, 100 * r.known, r.score.turn_deg, r.score.separation_min, 100 * r.score.error_rms, 100 * r.score.error_max, 100 * r.score.error_end);
}
