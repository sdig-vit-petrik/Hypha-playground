#include "slung_load/load_estimator.h"

#include <hypha/companions/node_state.h>

namespace slung_load {

LoadEstimator::LoadEstimator() : filter_(Vehicle::load(hypha::config().path("vehicle_file")))
{
  for (int i = 1; i <= kUavs; ++i) {
    odometry.emplace_back(*this, "uav" + std::to_string(i) + "_odometry");
    tension.emplace_back(*this, "uav" + std::to_string(i) + "_tension");
  }
  this->setTrigger(imu);
}

hypha::State LoadEstimator::step(const hypha::CycleTime&)
{
  for (int i = 0; i < kUavs; ++i) {
    if (odometry[i].fresh()) {
      filter_.uav(i, seconds(odometry[i]->header.stamp), fromMessage(*odometry[i]));
    }
    if (tension[i].fresh()) {
      filter_.tension(i, seconds(tension[i]->header.stamp), tension[i]->wrench.force.z);
    }
  }
  const uint64_t before = samples_;
  for (const sensor_msgs::Imu& sample : imu.samples()) {
    const double last = filter_.time();
    filter_.imu(seconds(sample.header.stamp), fromMessage(sample));
    samples_ += filter_.time() != last;
  }
  for (const slung_load_msgs::Ranges& sample : ranges.samples()) {
    for (int i = 0; i < kUavs; ++i) {
      filter_.range(i, seconds(sample.header.stamp), sample.range[i]);
    }
  }
  const auto state = filter_.formation();
  if (state && samples_ / 2 != before / 2) {
    slung_load_msgs::FormationState message = toMessage(*state, filter_.outside());
    message.header.stamp = hypha::toRosTime(hypha::Time::fromSeconds(filter_.time()));
    formation.send(message);
  }
  return state ? hypha::companions::stateOf(imu, "IMU") : hypha::waiting("no estimate");
}

}  // namespace slung_load
