#include "slung_load/uav_estimator.h"

namespace slung_load {

UavEstimator::UavEstimator()
  : filter_(Vehicle::load(hypha::config().path("vehicle_file"))),
    frame_(hypha::config().required<std::string>("frame", hypha::constraints::nonempty()))
{
  this->setTrigger(imu);
}

void UavEstimator::step(const hypha::CycleTime&)
{
  const double before = filter_.time();
  for (const sensor_msgs::Imu& sample : imu.samples()) {
    filter_.imu(seconds(sample.header.stamp), fromMessage(sample));
  }
  for (const slung_load_msgs::Fix& sample : fix.samples()) {
    filter_.fix(seconds(sample.header.stamp), fromMessage(sample));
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
}

}  // namespace slung_load
