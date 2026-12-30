#include "slung_load/uav_estimator.h"

#include <hypha/companions/node_state.h>

#include <hypha_log/hypha_log.h>

#include <algorithm>

HYPHA_LOG_MODULE_INIT("uav_estimator")

namespace slung_load {

UavEstimator::UavEstimator() : UavEstimator(Vehicle::load(hypha::config().path("vehicle_file"))) {}

UavEstimator::UavEstimator(const Vehicle& vehicle)
  : filter_(vehicle), watch_(vehicle),
    frame_(hypha::config().required<std::string>("frame", hypha::constraints::nonempty()))
{
  this->setTrigger(imu);
}

hypha::State UavEstimator::step(const hypha::CycleTime&)
{
  const double before = filter_.time();
  for (const sensor_msgs::Imu& sample : imu.samples()) {
    filter_.imu(seconds(sample.header.stamp), fromMessage(sample));
  }
  for (const slung_load_msgs::Fix& sample : fix.samples()) {
    filter_.fix(seconds(sample.header.stamp), fromMessage(sample));
  }
  if (tension.fresh()) {
    bool believed = believed_;
    if (counted.usable() && !imu.samples().empty()) {
      Felt felt{fromMessage(imu.samples().back()).accelerometer, {}};
      std::ranges::copy(counted->speed, felt.rotor_speeds.begin());
      const auto state = filter_.state();
      believed = watch_.believes(seconds(tension->header.stamp), tension->wrench.force.z, felt, state ? state->velocity.norm() : 0.0);
    }
    if (believed != believed_) {
      believed_ = believed;
      HYPHA_LOG_WARN("{}", believed ? "The load cell is believed again" : "The load cell is not believed: it does not fit the accelerometer and the thrust of the rotors");
    }
    if (believed) {
      pull.send(*tension);
    }
  }
  if (const auto state = filter_.state(); state && filter_.time() != before) {
    nav_msgs::Odometry message = toMessage(*state);
    message.header.stamp = hypha::toRosTime(hypha::Time::fromSeconds(filter_.time()));
    message.child_frame_id = frame_;
    const auto& p = filter_.estimate().p;
    for (int k = 0; k < 3; ++k) {
      message.pose.covariance[7 * k] = p(k, k);
      message.pose.covariance[7 * (k + 3)] = p(k + 6, k + 6);
      message.twist.covariance[7 * k] = p(k + 3, k + 3);
    }
    odometry.send(message);
  }
  return filter_.state() ? hypha::companions::stateOf(imu, "IMU") : hypha::waiting("no estimate yet");
}

}  // namespace slung_load
