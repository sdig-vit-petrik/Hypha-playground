#ifndef MRS_UAV_STEP_CONTEXT_H
#define MRS_UAV_STEP_CONTEXT_H

#include <hypha/cycle.h>

#include <geometry_msgs/QuaternionStamped.h>

#include <optional>

namespace mrs_uav_managers
{

/// What a plugin may read of its host in one step, beside the data the call carries. A plain
/// aggregate that the host fills: a plugin that needs more of the host (the transformer, which
/// exists only inside a step) gets a member here, and no plugin's signature changes.
struct StepContext
{
  /// The time of the step: `time.now` drives the plugin's timers, `time.stamp` is what a command carries.
  hypha::CycleTime time;

  /// The newest `hw_api/orientation` the UAV's hardware API reported, however old; empty before the first one.
  /// Upstream's FailsafeController subscribed to it by itself; the host owns the port and passes the value on.
  std::optional<geometry_msgs::QuaternionStamped> hw_api_orientation;
};

}  // namespace mrs_uav_managers

#endif
