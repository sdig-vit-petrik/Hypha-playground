#include "slung_load/whole_reference.h"

namespace slung_load::whole {

Eigen::Vector4d tensions(const Model& model, const World& x, const Unknown& d)
{
  Eigen::Vector4d t;
  for (int i = 0; i < 4; ++i) {
    t[i] = model.pull(x.load, x.uav[i], i, d, false).tension;
  }
  return t;
}

Slopes slopes(const Model& model, const Knot& at, const Unknown& base, bool quick)
{
  Slopes           s;
  constexpr double e = 1e-5;
  const World      after = model.step(at.x, at.u, base, kDesignStep, kInnerSteps, false);
  const auto       go = [&](const World& x, const Commands& u, const Unknown& d) { return errorOf(model.step(x, u, d, kDesignStep, kInnerSteps, false), after); };
  if (quick) {
    const Eigen::Vector4d pulls = tensions(model, at.x, base);
    for (int j = 0; j < kX; ++j) {
      const World up = moved(at.x, 1e-6 * Error::Unit(j));
      s.x.col(j) = go(up, at.u, base) / 1e-6, s.pull_x.col(j) = (tensions(model, up, base) - pulls) / 1e-6;
    }
    for (int j = 0; j < kU; ++j) {
      s.u.col(j) = go(at.x, at.u + 1e-6 * Commands::Unit(j), base) / 1e-6;
    }
    s.d.setZero(), s.pull_d.setZero();
    return s;
  }
  for (int j = 0; j < kX; ++j) {
    const World up = moved(at.x, e * Error::Unit(j)), down = moved(at.x, -e * Error::Unit(j));
    s.x.col(j) = (go(up, at.u, base) - go(down, at.u, base)) / (2 * e);
    s.pull_x.col(j) = (tensions(model, up, base) - tensions(model, down, base)) / (2 * e);
  }
  for (int j = 0; j < kU; ++j) {
    s.u.col(j) = (go(at.x, at.u + e * Commands::Unit(j), base) - go(at.x, at.u - e * Commands::Unit(j), base)) / (2 * e);
  }
  for (int j = 0; j < kP; ++j) {
    const double  g = j == 7 ? 1e-7 : 1e-5;
    const Unknown up = unknownOf(vectorOf(base) + g * Params::Unit(j)), down = unknownOf(vectorOf(base) - g * Params::Unit(j));
    s.d.col(j) = (go(at.x, at.u, up) - go(at.x, at.u, down)) / (2 * g);
    s.pull_d.col(j) = (tensions(model, at.x, up) - tensions(model, at.x, down)) / (2 * g);
  }
  return s;
}

void costs(const Weights& w, Error& q, Commands& r, Commands& slew)
{
  const auto sq = [](double size) { return 1 / (size * size); };
  q.setZero();
  q.head<kLoad>() << Vec3::Constant(sq(w.load_p)), Vec3::Constant(sq(w.load_v)), Vec3::Constant(sq(w.load_tilt)), Vec3::Constant(sq(w.load_rate));
  for (int i = 0; i < 4; ++i) {
    q.segment<kUav>(uavAt(i)) << Vec3::Constant(sq(w.uav_p)), Vec3::Constant(sq(w.uav_v)), sq(w.uav_tilt), sq(w.uav_tilt), sq(w.uav_rate),
      sq(w.uav_rate), 0, 0, 0;
    r.segment<3>(3 * i) << sq(w.thrust), sq(w.torque), sq(w.torque);
    slew.segment<3>(3 * i) << sq(w.thrust_slew), sq(w.torque_slew), sq(w.torque_slew);
    q.segment<3>(uavAt(i) + 10) = slew.segment<3>(3 * i);
  }
}

}  // namespace slung_load::whole
