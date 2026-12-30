#include "play_catch/estimator.h"

#include <hypha/companions/node_state.h>

namespace play_catch {

using slung_load::seconds;

Estimator::Estimator()
  : filter_(Setup::load(hypha::config().path("world_file")).aircraft),
    frame_(hypha::config().required<std::string>("frame", hypha::constraints::nonempty()))
{
  this->setTrigger(imu);
}

hypha::State Estimator::step(const hypha::CycleTime&)
{
  const double before = filter_.time();
  // the fix first, as it was measured before the sample that wakes this node was sent
  for (const slung_load_msgs::Fix& sample : fix.samples()) {
    filter_.fix(seconds(sample.header.stamp), slung_load::fromMessage(sample));
  }
  for (const sensor_msgs::Imu& sample : imu.samples()) {
    filter_.imu(seconds(sample.header.stamp), slung_load::fromMessage(sample));
  }
  if (const auto state = filter_.state(); state && filter_.time() != before) {
    nav_msgs::Odometry message = slung_load::toMessage(*state);
    message.header.stamp = hypha::toRosTime(hypha::Time::fromSeconds(filter_.time()));
    message.child_frame_id = frame_;
    odometry.send(message);
  }
  return filter_.state() ? hypha::companions::stateOf(imu, "IMU") : hypha::waiting("no estimate yet");
}

}  // namespace play_catch
