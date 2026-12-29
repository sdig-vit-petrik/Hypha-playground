"""Writes copies of src/plant.cpp and src/sensors.cpp into build/lab/review that can be made less kind, one thing at a time, by the
environment variable REAL ("name=value,name=value"), and builds the baseline of the bench with them: build/lab/review_real.

  stiff=K      cables K times as stiff; damp=D: their damping times D; sub=N: steps of 1/N ms (for stiff ones)
  inflow=C     N per m/s and rotor, that a rotor loses when it flies against its own axis (blade element and momentum: 0.39)
  hforce=C     N per m/s: the drag of the rotors in their plane, linear
  wake=S       S times the jet of air under each aircraft, on the others and the load (round free jet, no delay)
  cable=A      m^2, drag area of a cable, half of it at each end
  down=T       s, the lag of a rotor that slows down
  late=N       ms from the command to the rotor
  slow=S, wander=S   m: of the fixes, an error that wanders with a time constant of 20 s, S strong; the white one stays
  vibe=F       the white noise of the IMUs of the aircraft times F
  tach=P       part, by which each counted rotor speed is off, for a flight
  nlos=S       m, a bias of each range, for a flight
"""
import subprocess
from pathlib import Path

here = Path(__file__).resolve().parents[1]
out = here.parents[1] / "build" / "lab" / "review"
out.mkdir(parents=True, exist_ok=True)


def patch(text, *changes):
    for old, new in changes:
        assert text.count(old) == 1, (text.count(old), old)
        text = text.replace(old, new)
    return text


REAL = '''
#include <cstdlib>
#include <deque>
#include <string>
namespace {
double real(const char* name, double otherwise)
{
  const char*       all = std::getenv("REAL");
  const std::string text = "," + std::string(all ? all : ""), key = "," + std::string(name) + "=";
  const size_t      at = text.find(key);
  return at == std::string::npos ? otherwise : std::atof(text.c_str() + at + key.size());
}
}  // namespace
'''

plant = patch(
    (here / "src/plant.cpp").read_text(),
    ("namespace slung_load {\n", REAL + "namespace slung_load {\n"),
    ("  spec->option.timestep = kStep;\n", "  spec->option.timestep = kStep / real(\"sub\", 1);\n"),
    ("    std::ranges::for_each(lengths_,", "    stiffness_ *= real(\"stiff\", 1);\n    std::ranges::for_each(lengths_,"),
    ("vehicle_.cable_damping * speed.dot(direction)", "kDamp * vehicle_.cable_damping * speed.dot(direction)"),
    ("Plant::Cable Plant::cable(int i) const\n{\n", "Plant::Cable Plant::cable(int i) const\n{\n  static const double kDamp = real(\"damp\", 1);\n"),
    ("void Plant::step(const std::array<Rotors, kUavs>& thrusts)\n{\n  mju_zero(data_->xfrc_applied, 6 * model_->nbody);\n",
     '''void Plant::step(const std::array<Rotors, kUavs>& commanded)
{
  static const int    kSub = static_cast<int>(real("sub", 1)), kLate = static_cast<int>(real("late", 0));
  static const double kInflow = real("inflow", 0), kHforce = real("hforce", 0), kWake = real("wake", 0), kCable = real("cable", 0),
                      kDown = real("down", vehicle_.rotor_lag);
  static thread_local std::deque<std::array<Rotors, kUavs>> underway;
  if (steps_ == 0) {
    underway.assign(kLate, commanded);
  }
  underway.push_back(commanded);
  const std::array<Rotors, kUavs> thrusts = underway.front();
  underway.pop_front();
'''),
    ("  std::array<Vec3, kUavs + 1> force_on;\n", '''  for (int sub = 0; sub < kSub; ++sub) {
  mju_zero(data_->xfrc_applied, 6 * model_->nbody);
  std::array<Vec3, kUavs + 1> force_on;
  // the air at a place: the wind, and the jets of all aircraft but the one that is there
  const auto air = [&](const Vec3& at, int but) {
    Vec3 all = wind_;
    for (int j = 0; kWake > 0 && j < kUavs; ++j) {
      if (j == but) {
        continue;
      }
      const Body   other = body(j + 1);
      const Vec3   up = other.attitude * Vec3::UnitZ(), off = at - other.position;
      const double below = -off.dot(up), aside = (off + below * up).norm();
      double       thrust = 0;
      for (double speed : speeds_[j]) {
        thrust += vehicle_.thrustOf(speed);
      }
      if (below > 0.1) {
        const double start = 2 * std::sqrt(thrust / (2 * 1.225 * 0.35)), wide = std::max(0.25, 0.11 * below);
        all -= kWake * start * std::min(1.0, 5 * 0.47 / below) * std::exp(-0.693 * aside * aside / (wide * wide)) * up;
      }
    }
    return all;
  };
'''),
    ("apply(0, load, vehicle_.drag(vehicle_.load_area, load.velocity, wind_), Vec3::Zero());",
     "apply(0, load, vehicle_.drag(vehicle_.load_area, load.velocity, air(load.position, -1)), Vec3::Zero());"),
    ("wanted + (speeds_[i][r] - wanted) * std::exp(-kStep / vehicle_.rotor_lag)",
     "wanted + (speeds_[i][r] - wanted) * std::exp(-kStep / kSub / (speeds_[i][r] > wanted ? kDown : vehicle_.rotor_lag))"),
    ("vehicle_.thrustOf(speeds_[i][r]) : thrusts[i][r]);\n",
     '''vehicle_.thrustOf(speeds_[i][r]) : thrusts[i][r]);
      given[r] = std::max(0.0, given[r] - kInflow * speeds_[i][r] / 506.0 * (uav.velocity - blows).dot(uav.attitude * Vec3::UnitZ()));
'''),
    ("    Rotors     given;\n", "    Rotors     given;\n    const Vec3 blows = air(uav.position, i);\n"),
    ("apply(i + 1, uav, vehicle_.drag(vehicle_.uav_area, uav.velocity, wind_), Vec3::Zero());",
     '''apply(i + 1, uav, vehicle_.drag(vehicle_.uav_area, uav.velocity, blows), Vec3::Zero());
      const Vec3 up = uav.attitude * Vec3::UnitZ(), against = blows - uav.velocity;
      apply(i + 1, uav, kHforce * (against - against.dot(up) * up), Vec3::Zero());'''),
    ("    apply(0, load, -pull, -(load.attitude * vehicle_.load_hooks[i]).cross(pull));\n",
     '''    apply(0, load, -pull, -(load.attitude * vehicle_.load_hooks[i]).cross(pull));
    if (kCable > 0) {
      const Vec3 against = wind_ - (uav.velocity + load.velocity) / 2, across = against - against.dot(line.direction) * line.direction;
      const Vec3 half = 0.25 * vehicle_.air_density * kCable * across.norm() * across;
      apply(i + 1, uav, half, (uav.attitude * vehicle_.uav_hook).cross(half));
      apply(0, load, half, (load.attitude * vehicle_.load_hooks[i]).cross(half));
    }
'''),
    ("  mj_step(model_.get(), data_.get());\n", "  mj_step(model_.get(), data_.get());\n  }\n"),
)
(out / "plant.cpp").write_text(plant)

sensors = patch(
    (here / "src/sensors.cpp").read_text(),
    ("namespace slung_load {\n", REAL + '''namespace slung_load {
namespace {
thread_local std::optional<Random> extra;
thread_local std::array<Vec3, kUavs> wander;
thread_local std::array<double, kUavs> nlos;
thread_local std::array<Rotors, kUavs> tach;
}
'''),
    ("  for (int body = 0; body <= kUavs; ++body) {\n", '''  extra.emplace(effects.seed + 3000000);
  for (int i = 0; i < kUavs; ++i) {
    wander[i] = real("wander", 0) * extra->normal3();
    nlos[i] = real("nlos", 0) * extra->normal();
    for (double& each : tach[i]) {
      each = 1 + real("tach", 0) * extra->normal();
    }
  }
  for (int body = 0; body <= kUavs; ++body) {
'''),
    ("  return imu(i + 1);\n", '''  static const double kVibe = real("vibe", 1);
  Imu sample = imu(i + 1);
  if (kVibe > 1) {
    const double more = std::sqrt(kVibe * kVibe - 1);
    sample.gyro += more * noise_.gyro * extra->normal3();
    sample.accelerometer += more * noise_.accelerometer * extra->normal3();
  }
  return sample;
'''),
    ("  return {uav.position + noise_.position", '''  static const double kWander = real("wander", 0), kKeep = std::exp(-0.02 / 20.0);
  wander[i] = kKeep * wander[i] + kWander * std::sqrt(1 - kKeep * kKeep) * extra->normal3();
  return {uav.position + wander[i] + noise_.position'''),
    ("  return plant_.length(i) + ", "  return plant_.length(i) + nlos[i] + "),
    ("  return plant_.rotorSpeeds(i);\n", "  Rotors says = plant_.rotorSpeeds(i);\n  for (size_t r = 0; r < 4; ++r) {\n    says[r] *= tach[i][r];\n  }\n  return says;\n"),
)
(out / "sensors.cpp").write_text(sensors)
main = here / "lab" / "review_real.cpp"
main.write_text('/// The baseline on the plant and the sensors of review_real.py, which builds it.\n#include "duel_baseline.cpp"\n')
print(subprocess.run([here / "lab/build.sh", "lab/review_real.cpp", out / "plant.cpp", out / "sensors.cpp"], check=True, capture_output=True, text=True).stdout)
