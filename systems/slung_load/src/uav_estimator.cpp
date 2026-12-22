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
  for (const sensor_msgs::Imu& sample : imu.samples()) {
    filter_.imu(seconds(sample.header.stamp), fromMessage(sample));
  }
  for (const slung_load_msgs::Fix& sample : fix.samples()) {
    filter_.fix(seconds(sample.header.stamp), fromMessage(sample));
  }
  if (const auto state = filter_.state(); state && !imu.samples().empty()) {
    nav_msgs::Odometry message = toMessage(*state);
    message.header.stamp = hypha::toRosTime(hypha::Time::fromSeconds(filter_.time()));
    message.child_frame_id = frame_;
    odometry.send(message);
  }
}

}  // namespace slung_load
