// For looking into a flight of the law, not for judging it: how good its guess is, and what it would do if it knew parts of the truth.
//   probe_riccati SCENARIO FIRST LAST       ORACLE=load,uavs,mass,wind (any of them)   LOG=file.csv
#include "bench.h"
#include "riccati.h"
#include <fstream>
using namespace slung_load; using namespace slung_load::lab; using namespace slung_load::lab::riccati;
int main(int, char** argv)
{
  const Vehicle vehicle = Vehicle::load(VEHICLE_FILE);
  const std::string names = std::getenv("ORACLE") ? std::getenv("ORACLE") : "", which = argv[1];
  const bool has_load = names.find("load") != std::string::npos, has_uavs = names.find("uavs") != std::string::npos,
             has_mass = names.find("mass") != std::string::npos, has_wind = names.find("wind") != std::string::npos;
  std::ofstream log; if (std::getenv("LOG")) log.open(std::getenv("LOG"));
  for (Scenario scenario : scenarios()) {
    if (("," + which + ",").find("," + scenario.name + ",") == std::string::npos) continue;
    if (const char* no = std::getenv("NO")) {  // NO=wind,mismatch,noise,lag
      const std::string without = no;
      scenario.happens = [without, before = scenario.happens](test::Conditions& c) {
        before(c);
        const auto off = [&](const char* name) { return without.find(name) != std::string::npos; };
        c.effects.wind = c.effects.wind && !off("wind"), c.effects.mismatch = !off("mismatch"), c.effects.noise = !off("noise"), c.effects.rotor_lag = !off("lag");
        auto& h = c.effects.harsh;
        if (off("jets")) h.jets = 0;
        if (off("inflow")) h.inflow = 0;
        if (off("rdrag")) h.rotor_drag = 0;
        if (off("hard")) h.stiffer = 1;
        if (off("wander")) h.fix_wander = 0;
        if (off("imu")) h.imu_noise = 1;
        if (off("speed")) h.speed_off = 0;
        if (off("range")) h.range_off = 0;
        if (off("late")) h.late = 0;
        if (off("spin")) h.spin_down = 0;
        if (off("cablearea")) h.cable_area = 0;
        if (off("gusts")) c.effects.wind_turbulence = 0;
        if (off("length")) c.effects.length_off = 0;
        if (off("stiff")) c.effects.stiffness_most = 1.0;
        if (off("mass")) c.effects.mass_off = 0;
        if (off("rotors")) c.effects.thrust_off = 0;
      };
    }
    const Plan plan = planOf(vehicle, scenario.flight);
    double sum_rms = 0; int n = 0, lost = 0; Eigen::Matrix<double, 12, 1> all = Eigen::Matrix<double, 12, 1>::Zero();
    for (int seed = std::atoi(argv[2]); seed <= std::atoi(argv[3]); ++seed) {
      Riccati law;
      std::optional<Guess> truth;
      law.oracle = [&](Guess& g) {
        if (!truth) return;
        World x = truth->x;
        for (int k = 0; k < 1; ++k) x = law.design().model().step(x, law.last(), truth->d, 0.001);
        if (has_load) g.x.load = x.load;
        if (has_uavs) for (int i = 0; i < 4; ++i) g.x.uav[i] = x.uav[i];
        if (has_mass) g.d.mass = truth->d.mass;
        if (has_wind) g.d.wind = truth->d.wind;
      };
      Eigen::Matrix<double, 12, 1> sq = Eigen::Matrix<double, 12, 1>::Zero(); long count = 0;
      double gentle_sum = 0, strange_sum = 0;
      Vec3 mean = Vec3::Zero(), mean_uav = Vec3::Zero(), track = Vec3::Zero();
      const Result r = fly(law, vehicle, plan, scenario, seed, [&](double now, const Plant& plant, const Thrusts&, const Sight& sight) {
        const State s = plant.formation();
        Guess g;
        g.x.load = {part(s, at::position), part(s, at::velocity), attitude(s), part(s, at::body_rate)};
        for (int i = 0; i < 4; ++i) { const auto u = plant.uav(i); g.x.uav[i] = {u.position, u.velocity, u.attitude, u.rate}; g.x.push[i] = law.guess().x.push[i]; }
        g.d = law.guess().d; g.d.mass = plant.loadMass() / vehicle.load_mass - 1; g.d.wind = plant.wind();
        truth = g;
        const Guess& e = law.guess();
        if (std::getenv("SHOW") && count % std::atoi(std::getenv("SHOW")) == 0) {
          std::printf("%.2f load %4.0f %4.0f %4.0f mm guess %4.0f %4.0f %4.0f |T", now, 1e3 * (s[0] - plan.state(now)[0]), 1e3 * (s[1] - plan.state(now)[1]), 1e3 * (s[2] - plan.state(now)[2]), 1e3 * (e.x.load.p - g.x.load.p).x(), 1e3 * (e.x.load.p - g.x.load.p).y(), 1e3 * (e.x.load.p - g.x.load.p).z());
          for (int i = 0; i < 4; ++i) std::printf(" %5.1f", s[at::tension(i)]);
          std::printf(" |tilt");
          for (int i = 0; i < 4; ++i) std::printf(" %3.0f/%3.0f", 57.3 * std::acos((g.x.uav[i].q * Vec3::UnitZ()).z()), 57.3 * std::acos((law.design().at(now).x.uav[i].q * Vec3::UnitZ()).z()));
          std::printf(" |off cm");
          for (int i = 0; i < 4; ++i) std::printf(" %3.0f", 100 * (g.x.uav[i].p - law.design().at(now).x.uav[i].p).norm());
          std::printf(" |thrust");
          for (int i = 0; i < 4; ++i) std::printf(" %3.0f/%3.0f", law.last()[3 * i], law.guess().x.push[i].thrust);
          std::printf(" |force %.1f %.1f %.1f wind %.1f %.1f %.1f m %.2f more %.1f %.1f %.1f %.1f\n", e.d.force.x(), e.d.force.y(), e.d.force.z(), e.d.wind.x(), e.d.wind.y(), e.d.wind.z(), e.d.mass, law.more()[0], law.more()[1], law.more()[2], law.more()[3]);
        }
        if (std::getenv("FILTER") && count % std::max(2, std::atoi(std::getenv("FILTER"))) == 0) {
          std::array<Aircraft, 4> a = sight.own;
          const Vec3 true_p = part(s, at::position), lf = part(sight.formation, at::position) - true_p + (now - sight.formation_time) * part(s, at::velocity);
          const Vec3 un = Vec3::Constant(law.joint()->impossible({now, a, sight.formation, sight.outside}));
          std::printf("%.2f cells %d%d%d%d age %.0f ms T %.1f LF (%.1f %.1f %.1f) un (%.1f %.1f %.1f) joint (%.1f %.1f %.1f) | longer", now, sight.heard[0].tension.has_value(), sight.heard[1].tension.has_value(), sight.heard[2].tension.has_value(), sight.heard[3].tension.has_value(), 1e3 * (now - sight.formation_time), s[at::tension(0)], 1e3 * lf.x(), 1e3 * lf.y(), 1e3 * lf.z(), 1e3 * un.x(), 1e3 * un.y(), 1e3 * un.z(),
            1e3 * (e.x.load.p - true_p).x(), 1e3 * (e.x.load.p - true_p).y(), 1e3 * (e.x.load.p - true_p).z());
          for (int i = 0; i < 4; ++i) std::printf(" %.1f/%.1f", 1e3 * (e.d.longer[i] + s[at::tension(i)] * (1 / kStiffness + e.d.soft)), 1e3 * (plant.length(i) - 3.0));
          std::printf(" soft %.0f shove0 (%.2f %.2f %.2f) f %.3f/%.3f force (%.2f %.2f %.2f)\n", 1 / (1 / kStiffness + e.d.soft), e.d.shove[0].x(), e.d.shove[0].y(), e.d.shove[0].z(), law.joint()->factors()[0], plant.thrustFactor(0), e.d.force.x(), e.d.force.y(), e.d.force.z());
        }
        const Error off = errorOf(e.x, g.x);
        double uav = 0, uavv = 0, uavt = 0; Vec3 m = Vec3::Zero();
        for (int i = 0; i < 4; ++i) { uav += off.segment<3>(uavAt(i)).squaredNorm() / 4; uavv += off.segment<3>(uavAt(i) + 3).squaredNorm() / 4; uavt += off.segment<2>(uavAt(i) + 6).squaredNorm() / 4; m += off.segment<3>(uavAt(i)) / 4; }
        Eigen::Matrix<double, 12, 1> now_sq;
        now_sq << off.segment<3>(0).squaredNorm(), off.segment<3>(3).squaredNorm(), off.segment<3>(6).squaredNorm(), off.segment<3>(9).squaredNorm(), uav, uavv, uavt,
          m.squaredNorm(), std::pow(e.d.mass - g.d.mass, 2), (e.d.wind - g.d.wind).squaredNorm(), (off.segment<3>(0) - m).squaredNorm(), 0;
        gentle_sum += law.gentle(), strange_sum += law.joint() ? law.joint()->strange() : 0;
        sq += now_sq; ++count; mean += off.segment<3>(0); mean_uav += m;
        const Vec3 t = part(s, at::position) - part(plan.state(now), at::position); track += t;
        if (log && count % 5 == 0) {
          log << seed << ',' << now << ',' << t.transpose().format(Eigen::IOFormat(6, 0, ",")) << ',' << off.head<3>().transpose().format(Eigen::IOFormat(6, 0, ",")) << ',' << m.transpose().format(Eigen::IOFormat(6, 0, ","));
          for (int i = 0; i < 4; ++i) log << ',' << s[at::tension(i)];
          log << ',' << e.d.mass << ',' << g.d.mass << ',' << e.d.wind.transpose().format(Eigen::IOFormat(6, 0, ",")) << ',' << g.d.wind.transpose().format(Eigen::IOFormat(6, 0, ",")) << '\n';
        }
      });
      sq /= count; all += sq; lost += r.lost; sum_rms += r.lost ? 0 : r.score.error_rms; n += !r.lost;
      if (std::getenv("SEEDS")) { std::printf("%s,%d,%d,%.4f,%.4f,%.3f\n", scenario.name.c_str(), seed, r.lost, 100 * r.score.error_rms, 100 * std::sqrt(sq[0]), 1000 * r.score.slack_max); if (std::getenv("GENTLE")) std::printf("   gentle %.2f strange %.2f\n", gentle_sum / count, strange_sum / count); std::fflush(stdout); }
      if (std::getenv("EACH")) std::printf("%s %d lost %d rms %.2f max %.2f mean track (%.1f %.1f %.1f) mean guess error (%.1f %.1f %.1f) uavs (%.1f %.1f %.1f) mm\n", scenario.name.c_str(), seed, r.lost, 100 * r.score.error_rms, 100 * r.score.error_max,
        1e3 * track.x() / count, 1e3 * track.y() / count, 1e3 * track.z() / count, 1e3 * mean.x() / count, 1e3 * mean.y() / count, 1e3 * mean.z() / count, 1e3 * mean_uav.x() / count, 1e3 * mean_uav.y() / count, 1e3 * mean_uav.z() / count);
    }
    all = (all / (n + lost)).cwiseSqrt();
    if (std::getenv("SHORT")) { std::printf("%s %d %.2f %.2f %.2f\n", scenario.name.c_str(), lost, 100 * sum_rms / std::max(n, 1), 100 * all[0], 100 * all[7]); continue; }
    std::printf("%-14s lost %d rms %.2f cm | guess: load %.2f cm %.1f cm/s %.2f deg %.1f deg/s | uav %.2f cm %.1f cm/s %.2f deg | all uavs %.2f cm, load to them %.2f cm | mass %.1f %% wind %.2f m/s\n", scenario.name.c_str(), lost, 100 * sum_rms / std::max(n, 1),
      100 * all[0], 100 * all[1], 57.3 * all[2], 57.3 * all[3], 100 * all[4], 100 * all[5], 57.3 * all[6], 100 * all[7], 100 * all[10], 100 * all[8], all[9]);
  }
}
