#include "slung_load/formation_controller.h"

#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

#include <time.h>

HYPHA_LOG_MODULE_INIT("formation_controller")

namespace slung_load {

namespace {

constexpr auto   kKept = hypha::perStep(32);  // samples: a step that comes 60 ms late still has all of them
constexpr double kBlind = 0.1;  // s: an older estimate is not flown on
constexpr double kOver = 2.0;   // s, from the hover after one plan to the one before the next
constexpr double kOnto = 1.0;   // s, from that onto the plan with three aircraft: there the two do not meet

double processorMs()
{
  timespec now{};
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &now);
  return 1e3 * static_cast<double>(now.tv_sec) + 1e-6 * static_cast<double>(now.tv_nsec);
}

}  // namespace

FormationController::FormationController()
  : vehicle_(Vehicle::load(hypha::config().path("vehicle_file"))), orders_(vehicle_, Orders::Hover::as_planned),
    settle_s_(hypha::config().required<double>("settle_s", hypha::constraints::nonNegative())), filter_(vehicle_), law_(vehicle_)
{
  const std::string folder = hypha::config().optional<std::string>("design_folder") ? hypha::config().path("design_folder") : whole::designFolder();
  const bool        losses = hypha::config().optional<bool>("losses", true);
  HYPHA_LOG_INFO("The designs are taken from {}; if they are not there they are made now, which takes minutes", folder);
  courses_ = whole::makeCourses(vehicle_, orders_.plans(), folder, losses);
  for (int i = 1; i <= kUavs; ++i) {
    const std::string uav = "uav" + std::to_string(i);
    imu.emplace_back(*this, uav + "_imu", kKept);
    tension.emplace_back(*this, uav + "_tension", kKept);
    counted.emplace_back(*this, uav + "_counted", kKept);
    fix.emplace_back(*this, uav + "_fix", kKept);
    commands.emplace_back(*this, uav + "_command");
    pulls.emplace_back(*this, uav + "_pull");
  }
  this->setTrigger(load_imu);
}

void FormationController::hear(double now)
{
  const auto each = [&](const auto& samples, const auto& put) {
    for (const auto& sample : samples) {
      if (Tick* tick = ticks_.at(seconds(sample.header.stamp))) {
        put(*tick, sample);
      }
    }
  };
  for (int i = 0; i < kUavs; ++i) {
    each(imu[i].samples(), [i](Tick& tick, const auto& sample) { tick.aircraft[i].imu = fromMessage(sample); });
    each(tension[i].samples(), [i](Tick& tick, const auto& sample) { tick.aircraft[i].cell = sample.wrench.force.z; });
    each(fix[i].samples(), [i](Tick& tick, const auto& sample) { tick.aircraft[i].fix = fromMessage(sample); });
    each(counted[i].samples(), [i](Tick& tick, const auto& sample) {
      std::ranges::copy(sample.speed, tick.aircraft[i].rotor_speeds.emplace().begin());
    });
  }
  each(ranges.samples(), [](Tick& tick, const auto& sample) {
    for (int i = 0; i < kUavs; ++i) {
      tick.aircraft[i].range = sample.range[i];
    }
  });
  each(load_imu.samples(), [](Tick& tick, const auto& sample) { tick.load = fromMessage(sample); });

  const uint64_t before = heard_;
  while (const auto tick = ticks_.next(now)) {
    filter_.step(*tick);
    ++heard_;
    for (int i = 0; i < kUavs; ++i) {
      if (const auto& speeds = tick->aircraft[i].rotor_speeds; speeds && std::ranges::all_of(*speeds, [](double v) { return std::isfinite(v); })) {
        turning_[i] = *speeds;
      }
    }
  }
  if (const auto state = filter_.formation(); state && heard_ / 2 != before / 2) {
    slung_load_msgs::FormationState message = toMessage(*state, filter_.outside());
    message.header.stamp = hypha::toRosTime(hypha::Time::fromSeconds(filter_.time()));
    formation.send(message);
    const Learnt learnt = filter_.learnt();
    for (int i = 0; i < kUavs; ++i) {
      geometry_msgs::WrenchStamped pull;
      pull.header.stamp = message.header.stamp;
      pull.wrench.force.z = learnt.tension[i];
      pulls[i].send(pull);
    }
  }
}

void FormationController::obey(double now, const Vec3& load)
{
  if (!maneuver.usable()) {
    return;
  }
  const bool first = !orders_.plan();
  if (orders_.hear(*maneuver, now, load)) {
    const whole::Course& course = courses_.at(orders_.name());
    law_.fly(course.before, course.before_start, first ? 0.0 : kOver);
    begun_ = false;
  }
}

hypha::State FormationController::decide(double now)
{
  const auto state = filter_.formation();
  if (!state) {
    since_.reset();
    return hypha::waiting("no estimate yet");
  }
  since_ = since_.value_or(now);
  const bool blind = now - filter_.time() > kBlind;
  if (blind != std::exchange(blind_, blind)) {
    HYPHA_LOG_WARN("{}", blind ? "Nothing is heard any more: the aircraft fly by themselves" : "The sensors are heard again");
  }
  if (blind) {
    return hypha::degraded("nothing is heard any more: the aircraft fly by themselves");
  }
  this->obey(now, part(*state, at::position));
  if (!orders_.plan() || now < *since_ + settle_s_) {
    return hypha::waiting(orders_.plan() ? "the estimate settles" : "no plan yet");
  }
  if (!begun_ && now >= orders_.start()) {
    law_.fly(courses_.at(orders_.name()).plan, orders_.start(), law_.left() ? kOnto : 0.0);
    begun_ = true;
  }
  whole::Seen seen{.time = now, .known = filter_.time(), .formation = *state, .outside = filter_.outside(), .learnt = filter_.learnt()};
  for (int i = 0; i < kUavs; ++i) {
    seen.heard[i] = {seen.learnt.uavs[i].attitude, seen.learnt.uavs[i].rate, turning_[i]};
  }
  const whole::Thrusts thrusts = law_.step(seen, airborne.has() && airborne.lastKnown().data);
  if (law_.left() && !std::exchange(lost_, true)) {
    HYPHA_LOG_WARN("Aircraft {} {}: the other three go on", law_.left()->without + 1, law_.left()->hangs ? "hangs on its cable" : "has lost its cable");
  }
  const bool wild = !std::ranges::all_of(thrusts, [](const Rotors& each) { return std::ranges::all_of(each, [](double v) { return std::isfinite(v); }); });
  if (wild) {
    if (!std::exchange(wild_, true)) {
      HYPHA_LOG_ERROR("The law gives no number: the aircraft fly by themselves");
    }
    return hypha::degraded("the law gives no number: the aircraft fly by themselves");
  }
  wild_ = false;
  for (int i = 0; i < kUavs; ++i) {
    slung_load_msgs::RotorSpeeds message;
    message.header.stamp = hypha::toRosTime(hypha::Time::fromSeconds(filter_.time()));
    for (size_t r = 0; r < 4; ++r) {
      message.speed[r] = vehicle_.speedOf(std::clamp(thrusts[i][r], 0.0, vehicle_.rotor_max));
    }
    commands[i].send(message);
  }
  return lost_ ? hypha::degraded("three aircraft carry the load") : hypha::ready();
}

hypha::State FormationController::step(const hypha::CycleTime& time)
{
  const auto   begin = std::chrono::steady_clock::now();
  const double processor = processorMs(), now = time.now.seconds();
  // one step between two samples; the one that a sample is due for waits half a period longer, for the sample to come first
  this->setDeadline(time.now + hypha::Duration::fromSeconds((load_imu.samples().empty() ? 1.5 : 1.0) * whole::WholeLaw::kPeriod));
  this->hear(now);
  const hypha::State state = this->decide(now);
  std_msgs::Float64 message;
  message.data = processorMs() - processor;
  step_cpu_ms.send(message);
  message.data = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
  step_ms.send(message);
  return state;
}

}  // namespace slung_load
