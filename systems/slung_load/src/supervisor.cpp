#include "slung_load/supervisor.h"

#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <cmath>

HYPHA_LOG_MODULE_INIT("flight_supervisor")

namespace slung_load {

namespace {

double positive(const char* key)
{
  return hypha::config().required<double>(key, hypha::constraints::positive());
}

}  // namespace

Supervisor::Supervisor()
  : orders_(Vehicle::load(hypha::config().path("vehicle_file"))), off_m_(positive("off_m")), uncertain_m_(positive("uncertain_m")),
    slack_n_(positive("slack_n")), slack_s_(positive("slack_s")),
    wind_m_s_(positive("wind_m_s")), settle_s_(positive("settle_s"))
{
  for (int i = 1; i <= kUavs; ++i) {
    odometry.emplace_back(*this, "uav" + std::to_string(i) + "_odometry", hypha::advisory);
    tension.emplace_back(*this, "uav" + std::to_string(i) + "_tension", hypha::advisory);
  }
  this->setRate(hypha::Hz(50.0));
}

/// The first thing that is wrong, or nothing.
std::string Supervisor::wrong(double now)
{
  for (int i = 0; i < kUavs; ++i) {
    const std::string number = std::to_string(i + 1);
    if (!odometry[i].usable()) {
      return "uav" + number + " is silent";
    }
    const auto&  covariance = odometry[i]->pose.covariance;
    const double off = std::sqrt(std::max({covariance[0], covariance[7], covariance[14]}));
    if (!(off < uncertain_m_)) {
      return "uav" + number + " does not know where it is";
    }
    if (!tension[i].usable()) {
      return "cell" + number + " is silent, or does not fit the rotors";
    }
    if (tension[i]->wrench.force.z > slack_n_) {
      taut_[i] = now;
    } else if (!(now < taut_[i] + slack_s_)) {
      return "cable " + number + " is slack";
    }
  }
  if (!formation.usable()) {
    return "the formation is unknown";
  }
  if (!(outsideOf(*formation).wind.norm() < wind_m_s_)) {
    return "too much wind";
  }
  if (!step_ms.usable()) {
    return "the mpc is silent";
  }
  if (orders_.plan()) {
    const Vec3 wanted = part(orders_.plan()->state(seconds(formation->header.stamp) - orders_.start()), at::position);
    if (!((fromMessage(formation->pose.position) - wanted).norm() < off_m_)) {
      return "the load is not where it should be";
    }
  }
  return {};
}

hypha::State Supervisor::step(const hypha::CycleTime& time)
{
  const double now = time.now.seconds();
  if (maneuver.usable() && formation.usable()) {
    orders_.hear(*maneuver, now, fromMessage(formation->pose.position));
  }
  slung_load_msgs::Health message;
  message.header.stamp = time.stamp;
  message.reason = this->wrong(now);
  if (!message.reason.empty()) {
    well_.reset();
  } else if (now < well_.value_or(now) + settle_s_) {
    message.reason = "all is well, but not for long yet";
  }
  if (!well_ && message.reason.starts_with("all is well")) {
    well_ = now;
  }
  message.ready = message.reason.empty();
  if (message.reason != said_) {
    said_ = message.reason;
    HYPHA_LOG_INFO("{}", message.ready ? "Ready" : "Not ready: " + said_);
  }
  health.send(message);
  return hypha::ready();
}

}  // namespace slung_load
